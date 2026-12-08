//! `vg-cli list`: the built-in scenarios.

use vg_eval::{ScenarioCategory, list_scenarios};

pub fn run() {
    for d in list_scenarios() {
        let cat = match d.category {
            ScenarioCategory::Showcase => "show",
            ScenarioCategory::Regression => "regr",
        };
        println!(
            "{:<36} [tier {} | {:<5}] {} — {}",
            d.slug,
            d.fidelity.code(),
            cat,
            d.title,
            d.description
        );
    }
}
