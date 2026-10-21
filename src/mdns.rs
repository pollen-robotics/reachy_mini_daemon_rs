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

/// The persisted rename (utils/robot_name.py), else `--robot-name`'s default.
pub fn robot_name() -> String {
    std::fs::read_to_string(glib::home_dir().join(".config/reachy_mini/robot_name.json"))
        .ok()
        .and_then(|s| serde_json::from_str::<serde_json::Value>(&s).ok())
        .and_then(|v| v["name"].as_str().map(str::to_owned))
        .filter(|n| !n.is_empty())
        .unwrap_or_else(|| "reachy_mini".into())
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
    let name = robot_name();
    let mut txt = vec![
        format!("version={}", env!("CARGO_PKG_VERSION")),
        format!("robot_name={name}"),
        "ws_path=/ws/sdk".into(),
        format!("address={}", local_ip()),
        format!("model={model}"),
        "manufacturer=Pollen Robotics".into(),
        "caps=camera,mic,speaker,motion,apps".into(),
        "api=rest+ws".into(),
    ];
    txt.extend(hardware_id().map(|id| format!("unit_id={id}")));
    let txt: Vec<Vec<u8>> = txt.into_iter().map(String::into_bytes).collect();

    // Adds the record under `name`, else the next free one ("name #2").
    let add = {
        let (conn, group) = (conn.clone(), group.clone());
        move |mut name: String| -> Result<String, glib::Error> {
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
    let name = Rc::new(RefCell::new(add(name)?));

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
