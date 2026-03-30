use std::fs;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    let flatc = flatc_path();

    let out_dir = PathBuf::from(std::env::var("OUT_DIR").unwrap());
    let fbs_out = out_dir.join("fbs");
    fs::create_dir_all(&fbs_out).unwrap();

    let fbs_files = [
        "fbs/builtin_interfaces/Time.fbs",
        "fbs/builtin_interfaces/Duration.fbs",
        "fbs/std_msgs/Header.fbs",
        "fbs/geometry_msgs/Vector3.fbs",
        "fbs/geometry_msgs/Quaternion.fbs",
        "fbs/geometry_msgs/Point.fbs",
        "fbs/geometry_msgs/Pose.fbs",
        "fbs/geometry_msgs/PoseWithCovariance.fbs",
        "fbs/geometry_msgs/Twist.fbs",
        "fbs/geometry_msgs/TwistWithCovariance.fbs",
        "fbs/nav_msgs/Odometry.fbs",
        "fbs/sensor_msgs/Imu.fbs",
    ];

    let status = Command::new(&flatc)
        .arg("--rust")
        .arg("--gen-mutable")
        .arg("-o").arg(&fbs_out)
        .arg("-I").arg("fbs")
        .args(&fbs_files)
        .status()
        .expect("failed to execute flatc");

    if !status.success() {
        panic!("flatc failed — check fbs/ schemas");
    }

    // Build fbs_modules.rs: module declarations with absolute include! paths.
    // These land at crate root (via include! in main.rs) so that
    // `use crate::Time_generated::*` in the generated cross-references resolves correctly.
    let stems = [
        "Time", "Duration", "Header",
        "Vector3", "Quaternion", "Point",
        "Pose", "PoseWithCovariance",
        "Twist", "TwistWithCovariance",
        "Odometry",
        "Imu",
    ];

    let mut mods = String::new();
    for stem in &stems {
        let rs_path = fbs_out.join(format!("{stem}_generated.rs"));
        if !rs_path.exists() {
            panic!("flatc did not produce {}", rs_path.display());
        }
        mods.push_str(&format!(
            "#[allow(unused, dead_code, non_camel_case_types, non_snake_case, clippy::all)]\npub mod {stem}_generated {{\n    include!({path:?});\n}}\npub use {stem}_generated::*;\n\n",
            path = rs_path,
        ));
    }

    fs::write(out_dir.join("fbs_modules.rs"), mods).unwrap();

    for f in &fbs_files {
        println!("cargo:rerun-if-changed={f}");
    }
    println!("cargo:rerun-if-changed=build.rs");
}

fn flatc_path() -> String {
    // Prefer the binary installed in ~/.local/bin; fall back to PATH.
    let local = format!("{}/.local/bin/flatc", std::env::var("HOME").unwrap_or_default());
    if std::path::Path::new(&local).exists() {
        return local;
    }
    // Try PATH
    let check = Command::new("flatc").arg("--version").output();
    if check.map(|o| o.status.success()).unwrap_or(false) {
        return "flatc".to_string();
    }
    panic!("flatc not found. Install from https://github.com/google/flatbuffers/releases or: sudo apt install flatbuffers-compiler");
}
