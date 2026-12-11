//! Embeds the app icon (and version info) into the Windows exe.

fn main() {
    println!("cargo:rerun-if-changed=assets/icon.ico");
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("windows") {
        winresource::WindowsResource::new()
            .set_icon("assets/icon.ico")
            .set("ProductName", "ROS 2 DDS Viewer")
            .compile()
            .expect("embed the Windows icon resource");
    }
}
