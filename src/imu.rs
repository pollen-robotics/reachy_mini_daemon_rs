// SPDX-License-Identifier: Apache-2.0

//! The Wireless's IMU (robot/backend.py + Pollen's bmi088 library): a BMI088
//! on /dev/i2c-4, read every 20 ms on the main loop, its orientation from
//! ahrs' Madgwick (scripts/imu_ref.py). Broadcast as `imu_data` on /ws/sdk
//! (the SDK's `mini.imu`), and served by get_imu, /api/state/imu and the
//! state snapshot while fresh.
//!
//! Each tick reads the accelerometer and gyroscope once: bmi088's get_quat
//! read both again for the filter.

use std::cell::RefCell;
use std::fs::File;
use std::io::{Read, Write};
use std::os::fd::AsRawFd;
use std::time::{Duration, Instant};

use serde::Serialize;
use serde_json::{Value, json};
use utoipa::ToSchema;

unsafe extern "C" {
    fn ioctl(fd: i32, request: u64, ...) -> i32;
}

/// linux/i2c-dev.h: the address the next read/write goes to.
const I2C_SLAVE: u64 = 0x0703;
const BUS: &str = "/dev/i2c-4";
const ACC: u16 = 0x18;
const GYRO: u16 = 0x69;
/// bmi088's defaults: ±3 g, ±500 °/s, 100 Hz bandwidths.
const ACC_LSB_PER_G: f64 = 10920.0;
const GYRO_LSB_PER_DPS: f64 = 65.536;
const G: f64 = 9.80665;
/// The control loop's period, which Python's filter step assumed.
const PERIOD: Duration = Duration::from_millis(20);
/// IMU_CACHE_FRESH_S: older, the reading is reported as absent.
const FRESH: Duration = Duration::from_millis(500);
/// ahrs' Madgwick gain for an IMU without magnetometer.
const GAIN: f64 = 0.033;

/// io.protocol.ImuData.
#[derive(Clone, Serialize, ToSchema)]
pub struct ImuData {
    /// m/s².
    pub accelerometer: [f64; 3],
    /// rad/s.
    pub gyroscope: [f64; 3],
    /// w first.
    pub quaternion: [f64; 4],
    /// °C.
    pub temperature: f64,
}

thread_local! {
    static LATEST: RefCell<Option<(ImuData, Instant)>> = const { RefCell::new(None) };
}

/// The latest reading, if fresh. Main loop.
pub fn latest() -> Option<ImuData> {
    LATEST.with_borrow(|l| {
        l.as_ref()
            .filter(|(_, at)| at.elapsed() <= FRESH)
            .map(|(d, _)| d.clone())
    })
}

/// The latest reading as JSON, null without one.
pub fn latest_json() -> Value {
    latest().map_or(Value::Null, |d| json!(d))
}

struct Bus(File);

impl Bus {
    fn select(&self, addr: u16) -> std::io::Result<()> {
        // SAFETY: an ioctl on an fd we own, with an integer argument.
        if unsafe { ioctl(self.0.as_raw_fd(), I2C_SLAVE, u64::from(addr)) } < 0 {
            return Err(std::io::Error::last_os_error());
        }
        Ok(())
    }

    fn write(&mut self, addr: u16, reg: u8, value: u8) -> std::io::Result<()> {
        self.select(addr)?;
        self.0.write_all(&[reg, value])
    }

    fn read<const N: usize>(&mut self, addr: u16, reg: u8) -> std::io::Result<[u8; N]> {
        self.select(addr)?;
        self.0.write_all(&[reg])?;
        let mut buf = [0; N];
        self.0.read_exact(&mut buf)?;
        Ok(buf)
    }
}

/// Three little-endian i16s.
fn xyz(b: [u8; 6], scale: f64) -> [f64; 3] {
    [0, 2, 4].map(|i| f64::from(i16::from_le_bytes([b[i], b[i + 1]])) / scale)
}

/// The datasheet's temperature: an 11-bit two's complement, 0.125 °C a
/// step from 23 °C. bmi088 left out the sign: below 23 °C it read ~279 °C.
fn temperature(msb: u8, lsb: u8) -> f64 {
    let raw = (i32::from(msb) << 3) | (i32::from(lsb) >> 5);
    let raw = if raw > 1023 { raw - 2048 } else { raw };
    f64::from(raw) * 0.125 + 23.0
}

fn mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

fn norm<const N: usize>(v: [f64; N]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

/// ahrs.filters.Madgwick.updateIMU: `gyr` in rad/s, `acc` in any unit (it
/// is normalised). A zero gyro keeps `q`, a zero accel skips the correction.
fn madgwick(q: [f64; 4], gyr: [f64; 3], acc: [f64; 3], dt: f64) -> [f64; 4] {
    if norm(gyr) == 0.0 {
        return q;
    }
    let q = q.map(|v| v / norm(q));
    let mut dq = mul(q, [0.0, gyr[0], gyr[1], gyr[2]]).map(|v| 0.5 * v);
    let a_norm = norm(acc);
    if a_norm > 0.0 {
        let a = acc.map(|v| v / a_norm);
        let [w, x, y, z] = q;
        let f = [
            2.0 * (x * z - w * y) - a[0],
            2.0 * (w * x + y * z) - a[1],
            2.0 * (0.5 - x * x - y * y) - a[2],
        ];
        if norm(f) > 0.0 {
            let j = [
                [-2.0 * y, 2.0 * z, -2.0 * w, 2.0 * x],
                [2.0 * x, 2.0 * w, 2.0 * z, 2.0 * y],
                [0.0, -4.0 * x, -4.0 * y, 0.0],
            ];
            let grad: [f64; 4] = std::array::from_fn(|c| (0..3).map(|r| j[r][c] * f[r]).sum());
            let g = norm(grad);
            for (d, gr) in dq.iter_mut().zip(grad) {
                *d -= GAIN * gr / g;
            }
        }
    }
    let next: [f64; 4] = std::array::from_fn(|i| q[i] + dq[i] * dt);
    next.map(|v| v / norm(next))
}

struct Imu {
    bus: Bus,
    q: [f64; 4],
    last: Instant,
}

impl Imu {
    /// bmi088's _start: bandwidths and ranges, accelerometer powered on.
    fn open() -> std::io::Result<Imu> {
        let mut bus = Bus(File::options().read(true).write(true).open(BUS)?);
        bus.write(ACC, 0x40, 0xA8)?;
        bus.write(ACC, 0x41, 0x00)?;
        bus.write(GYRO, 0x0F, 0x02)?;
        bus.write(GYRO, 0x10, 0x05)?;
        bus.write(ACC, 0x7D, 0x00)?;
        bus.write(ACC, 0x7D, 0x04)?;
        Ok(Imu {
            bus,
            q: [1.0, 0.0, 0.0, 0.0],
            last: Instant::now(),
        })
    }

    fn read(&mut self) -> std::io::Result<ImuData> {
        let acc_g = xyz(self.bus.read(ACC, 0x12)?, ACC_LSB_PER_G);
        let gyro = xyz(self.bus.read(GYRO, 0x02)?, GYRO_LSB_PER_DPS).map(f64::to_radians);
        let [msb, lsb] = self.bus.read(ACC, 0x22)?;
        // Measured, where Python took the nominal 20 ms.
        let dt = self.last.elapsed().as_secs_f64().clamp(0.001, 0.1);
        self.last = Instant::now();
        self.q = madgwick(self.q, gyro, acc_g, dt);
        Ok(ImuData {
            accelerometer: acc_g.map(|a| a * G),
            gyroscope: gyro,
            quaternion: self.q,
            temperature: temperature(msb, lsb),
        })
    }
}

/// Reads the IMU every 20 ms for the daemon's life; without one (Lite, the
/// mock bus, a missing bus) the reading stays null. Main loop.
pub fn start() {
    let mut imu = match Imu::open() {
        Ok(imu) => imu,
        Err(e) => return eprintln!("imu: none ({BUS}: {e})"),
    };
    let mut failing = false;
    glib::timeout_add_local(PERIOD, move || {
        match imu.read() {
            Ok(data) => {
                failing = false;
                let mut msg = json!(data);
                msg["type"] = "imu_data".into();
                crate::sdk::broadcast(&msg.to_string());
                LATEST.set(Some((data, Instant::now())));
            }
            // Once per failing streak, not 50 times a second.
            Err(e) if !failing => {
                failing = true;
                eprintln!("imu: read failed: {e}");
            }
            Err(_) => (),
        }
        glib::ControlFlow::Continue
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    /// scripts/imu_ref.py's samples.
    fn sample(i: u32) -> ([f64; 3], [f64; 3]) {
        let i = f64::from(i);
        let mut gyr = [
            0.3 * (i / 7.0).sin(),
            -0.2 + 0.01 * i,
            0.05 * (i / 3.0).cos(),
        ];
        let mut acc = [0.1 * (i / 5.0).sin(), 0.2, 0.98 + 0.01 * i.cos()];
        if i == 5.0 {
            gyr = [0.0; 3];
        }
        if i == 7.0 {
            acc = [0.0; 3];
        }
        (gyr, acc)
    }

    #[test]
    fn madgwick_matches_ahrs() {
        // scripts/imu_ref.py's output.
        let expected = [
            (
                1,
                [
                    0.999997369907670,
                    0.001083880006074,
                    -0.001965234627724,
                    0.000472477230495,
                ],
            ),
            (
                10,
                [
                    0.999640063151145,
                    0.022540446977114,
                    -0.014533239527686,
                    -0.000676270713941,
                ],
            ),
            (
                50,
                [
                    0.998997587816997,
                    0.033950949883314,
                    0.029168947429437,
                    -0.000570126039379,
                ],
            ),
        ];
        let mut q = [1.0, 0.0, 0.0, 0.0];
        for i in 1..=50 {
            let (gyr, acc) = sample(i);
            q = madgwick(q, gyr, acc, 0.02);
            if let Some((_, want)) = expected.iter().find(|(n, _)| *n == i) {
                for (got, want) in q.iter().zip(want) {
                    assert!((got - want).abs() < 1e-12, "step {i}: {q:?} vs {want:?}");
                }
            }
        }
    }

    #[test]
    fn temperature_is_signed() {
        assert_eq!(temperature(0x2C, 0x80), 23.0 + 356.0 * 0.125); // 67.5 °C
        assert_eq!(temperature(0, 0), 23.0);
        assert_eq!(temperature(0xFF, 0xE0), 23.0 - 0.125); // -1
        assert_eq!(temperature(0x80, 0x00), 23.0 - 1024.0 * 0.125); // -1024
    }

    #[test]
    fn axes_are_signed_little_endian() {
        assert_eq!(
            xyz([0xA8, 0x2A, 0x58, 0xD5, 0, 0], ACC_LSB_PER_G),
            [1.0, -1.0, 0.0]
        );
    }
}
