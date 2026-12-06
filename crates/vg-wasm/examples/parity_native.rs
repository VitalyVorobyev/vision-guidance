//! Prints the native results of the parity cases as one JSON document on stdout.
//! Used by `book/check-demo-parity.sh`.

use serde_json::{Value, json};
use vg_wasm::api::{dls_sweep, pose_reach_run};
use vg_wasm::parity::{ParityCase, parity_cases};

fn main() {
    let mut out = Vec::new();
    for case in parity_cases() {
        let (name, result): (String, Value) = match case {
            ParityCase::PoseReach { name, options } => {
                let r = pose_reach_run(&options).expect("pose reach run");
                (name, serde_json::to_value(r).expect("serialise"))
            }
            ParityCase::Dls { name, options } => {
                let r = dls_sweep(&options).expect("dls sweep");
                (name, serde_json::to_value(r).expect("serialise"))
            }
        };
        out.push(json!({ "name": name, "result": result }));
    }
    println!(
        "{}",
        serde_json::to_string(&Value::Array(out)).expect("serialise")
    );
}
