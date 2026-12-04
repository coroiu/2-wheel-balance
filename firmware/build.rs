use std::collections::HashMap;

const KEYS: [&str; 3] = ["WIFI_SSID", "WIFI_PASS", "ROBOT_TOKEN"];

fn main() {
    embuild::espidf::sysenv::output();

    // Reported by the `version` command, to tell which build is running.
    for path in ["../.git/logs/HEAD", "src", "../balance-core/src"] {
        println!("cargo:rerun-if-changed={path}");
    }
    let version = std::process::Command::new("git")
        .args(["describe", "--always", "--dirty"])
        .output()
        .ok()
        .filter(|o| o.status.success())
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_owned())
        .unwrap_or_else(|| "unknown".into());
    println!("cargo:rustc-env=BUILD_VERSION={version}");

    // Secrets come from an untracked file. Without it, Wi-Fi is disabled.
    println!("cargo:rerun-if-changed=wifi.env");
    let text = std::fs::read_to_string("wifi.env").unwrap_or_default();
    let values: HashMap<&str, &str> = text
        .lines()
        .filter(|line| !line.starts_with('#'))
        .filter_map(|line| line.split_once('='))
        .collect();
    for key in KEYS {
        println!(
            "cargo:rustc-env={key}={}",
            values.get(key).copied().unwrap_or_default()
        );
    }
}
