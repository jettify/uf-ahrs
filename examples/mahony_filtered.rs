#![allow(
    clippy::print_stdout,
    reason = "This example prints the estimated orientation."
)]
use core::time::Duration;

use nalgebra::Vector3;
use uf_ahrs::Ahrs;
use uf_ahrs::AhrsWithDt;
use uf_ahrs::Mahony;
use uf_ahrs::MahonyParams;

fn main() {
    let mut filter = Mahony::new(
        Duration::from_millis(10),
        MahonyParams {
            // VQF style prefiltering to imrove accuracy
            tau_accelerometer: Duration::from_millis(750),
            ..Default::default()
        },
    );
    let gyro = Vector3::zeros();
    let accel = Vector3::new(0.0, 0.0, 9.81);
    let orientation = filter.update_imu(gyro, accel);
    println!("Fixed period: {:?}", orientation.euler_angles());
    let orientation =
        filter.update_external_heading_with_dt(Duration::from_millis(12), gyro, accel, 0.2);
    println!(
        "Variable period: {:?}; bias rad/s: {:?}",
        orientation.euler_angles(),
        filter.bias
    );
}
