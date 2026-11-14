//! Coludo project, copyright under MIT license, Alexander Moiseichuk
//!
//! esp-idf-sys's cfgs, include paths and link arguments relayed to the runner's build script, as esp-idf-svc's build
//! script relays them.

fn main() {
    embuild::espidf::sysenv::relay();
}
