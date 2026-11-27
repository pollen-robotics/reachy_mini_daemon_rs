// SPDX-License-Identifier: Apache-2.0

//! The LAN record of utils/discovery.py (`_reachy-mini._tcp`, same TXT),
//! published through avahi-daemon's D-Bus API rather than an in-process
//! responder. Avahi withdraws it when the daemon leaves the bus.

use std::cell::RefCell;
use std::net::UdpSocket;
use std::rc::Rc;

use glib::prelude::*;
use soup::gio;

const AVAHI: &str = "org.freedesktop.Avahi";
const ENTRY_GROUP: &str = "org.freedesktop.Avahi.EntryGroup";
const SERVICE_TYPE: &str = "_reachy-mini._tcp";
const COLLISION: i32 = 3; // AVAHI_ENTRY_GROUP_COLLISION
const COLLISION_ERROR: &str = "org.freedesktop.Avahi.CollisionError";

/// robot_name.MAX_ROBOT_NAME_LENGTH.
const MAX_NAME_CHARS: usize = 64;

/// Re-publishes the record under a new name.
type Rename = Rc<dyn Fn(String)>;

thread_local! {
    // Set by publish(). Main loop.
    static RENAME: RefCell<Option<Rename>> = RefCell::default();
}

/// utils/robot_name.get_robot_name: the persisted rename, if any; a rename
/// from before the move to the config dir still counts.
pub fn stored_name() -> Option<String> {
    use crate::config::{legacy_robot_name_path, robot_name_path};
    [robot_name_path(), legacy_robot_name_path()]
        .iter()
        .find_map(|path| {
            std::fs::read_to_string(path)
                .ok()
                .and_then(|s| serde_json::from_str::<serde_json::Value>(&s).ok())
                .and_then(|v| v["name"].as_str().map(|n| n.trim().to_owned()))
                .filter(|n| !n.is_empty())
        })
}

/// The persisted rename, else `--robot-name`'s default.
pub fn robot_name() -> String {
    stored_name().unwrap_or_else(|| "reachy_mini".into())
}

/// robot_name.set_robot_name, applied live to the mDNS record (status reads
/// the file each time). The stored name (trimmed, capped), None if empty or
/// unwritable.
pub fn set_robot_name(name: &str) -> Option<String> {
    let name: String = name.trim().chars().take(MAX_NAME_CHARS).collect();
    if name.is_empty() {
        return None;
    }
    let path = crate::config::robot_name_path();
    let written = std::fs::create_dir_all(path.parent()?).and_then(|_| {
        std::fs::write(
            &path,
            format!("{{\"name\": {}}}", serde_json::Value::from(name.as_str())),
        )
    });
    if let Err(e) = written {
        eprintln!("robot name: not written: {e}");
        return None;
    }
    if let Some(rename) = RENAME.with_borrow(|r| r.clone()) {
        rename(name.clone());
    }
    Some(name)
}

/// utils/hardware_id.py: the Pollen audio device's USB serial, hashed so the
/// raw serial never leaves the robot.
pub fn hardware_id() -> Option<String> {
    std::fs::read_dir("/sys/bus/usb/devices")
        .ok()?
        .flatten()
        .find_map(|dev| {
            let read = |f| std::fs::read_to_string(dev.path().join(f)).ok();
            let ours = read("idVendor")?.trim() == "38fb" && read("idProduct")?.trim() == "1001";
            let serial = read("serial").filter(|_| ours)?;
            let hash =
                glib::compute_checksum_for_string(glib::ChecksumType::Sha256, serial.trim())?;
            Some(hash[..16].to_owned())
        })
}

/// The IP the LAN route goes out of; connecting a UDP socket sends nothing.
pub fn local_ip() -> String {
    UdpSocket::bind("0.0.0.0:0")
        .and_then(|s| s.connect("224.0.0.1:9").and(s.local_addr()))
        .map_or("127.0.0.1".into(), |a| a.ip().to_string())
}

fn call(
    conn: &gio::DBusConnection,
    path: &str,
    method: &str,
    args: Option<&glib::Variant>,
) -> Result<glib::Variant, glib::Error> {
    let (iface, path) = match path {
        "/" => ("org.freedesktop.Avahi.Server", path),
        _ => (ENTRY_GROUP, path),
    };
    conn.call_sync(
        Some(AVAHI),
        path,
        iface,
        method,
        args,
        None,
        gio::DBusCallFlags::NONE,
        -1,
        gio::Cancellable::NONE,
    )
}

/// Publishes the record; keep the returned subscription alive, it renames
/// the record on a name collision (every robot starts as `reachy_mini`).
pub fn publish(port: u16, wireless: bool) -> Result<gio::SignalSubscription, glib::Error> {
    let conn = gio::bus_get_sync(gio::BusType::System, gio::Cancellable::NONE)?;
    let group = call(&conn, "/", "EntryGroupNew", None)?
        .child_value(0)
        .str()
        .unwrap_or_default()
        .to_owned();
    let model = if wireless {
        "Reachy Mini Wireless"
    } else {
        "Reachy Mini Lite"
    };
    let unit_id = hardware_id();
    let txt = move |name: &str| -> Vec<Vec<u8>> {
        let mut txt = vec![
            format!("version={}", crate::api::protocol::API_VERSION),
            format!("robot_name={name}"),
            "ws_path=/ws/sdk".into(),
            format!("address={}", local_ip()),
            format!("model={model}"),
            "manufacturer=Pollen Robotics".into(),
            "caps=camera,mic,speaker,motion,apps".into(),
            "api=rest+ws".into(),
        ];
        txt.extend(unit_id.as_ref().map(|id| format!("unit_id={id}")));
        txt.into_iter().map(String::into_bytes).collect()
    };

    // Adds the record under `name`, else the next free one ("name #2").
    let add = {
        let (conn, group) = (conn.clone(), group.clone());
        move |mut name: String| -> Result<String, glib::Error> {
            let txt = txt(&name);
            loop {
                let service = (
                    -1i32,
                    -1i32,
                    0u32,
                    name.as_str(),
                    SERVICE_TYPE,
                    "",
                    "",
                    port,
                    &txt,
                );
                match call(&conn, &group, "AddService", Some(&service.to_variant())) {
                    Err(e)
                        if gio::DBusError::remote_error(&e).as_deref() == Some(COLLISION_ERROR) =>
                    {
                        name = alternative(&conn, &name)?
                    }
                    r => break r.map(|_| ()),
                }
            }?;
            call(&conn, &group, "Commit", None)?;
            println!("mDNS: {name}.{SERVICE_TYPE} on port {port}");
            Ok(name)
        }
    };
    let add = Rc::new(add);
    let name = Rc::new(RefCell::new(add(robot_name())?));
    {
        let (conn, group, add, name) = (conn.clone(), group.clone(), add.clone(), name.clone());
        let rename: Rename = Rc::new(move |new: String| {
            match call(&conn, &group, "Reset", None).and_then(|_| add(new)) {
                Ok(n) => *name.borrow_mut() = n,
                Err(e) => eprintln!("mDNS: rename failed: {e}"),
            }
        });
        RENAME.set(Some(rename));
    }

    // A collision found later, by probing the network.
    Ok(conn.subscribe_to_signal(
        Some(AVAHI),
        Some(ENTRY_GROUP),
        Some("StateChanged"),
        Some(&group.clone()),
        None,
        gio::DBusSignalFlags::NONE,
        move |signal| {
            if signal.parameters.child_value(0).get::<i32>() != Some(COLLISION) {
                return;
            }
            let conn = signal.connection;
            let renamed = alternative(conn, &name.borrow()).and_then(|n| {
                call(conn, &group, "Reset", None)?;
                add(n)
            });
            match renamed {
                Ok(n) => *name.borrow_mut() = n,
                Err(e) => eprintln!("mDNS: rename failed: {e}"),
            }
        },
    ))
}

fn alternative(conn: &gio::DBusConnection, name: &str) -> Result<String, glib::Error> {
    let reply = call(
        conn,
        "/",
        "GetAlternativeServiceName",
        Some(&(name,).to_variant()),
    )?;
    Ok(reply.child_value(0).str().unwrap_or(name).to_owned())
}
