
    /// Reviewer probe 2: named cases, several noise draws each.
    #[test]
    fn reviewer_focus() {
        use std::io::Write as _;
        let mut f = std::fs::File::create(std::env::var("ROUT").unwrap()).unwrap();
        let assumed = test_calibration();
        let mut go = |name: String, draws: u64, dns: &[f64], tilt: f64, hgt: &dyn Fn(f64) -> f64| {
            let lean = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), tilt.to_radians());
            let at = Translation3::new(0.45, 0.0, 0.0);
            let cam = at * lean * at.inverse() * camera_over_the_seam(2.0);
            let clean = render_synthetic_profile_image(&assumed, &cam, |v| mm_to_m(hgt(m_to_mm(v))), &[]);
            for &dn in dns {
                for d in 0..(if dn == 0.0 { 1 } else { draws }) {
                    let mut rng = vg_core::DeterministicRng::new(5000 + d);
                    let noisy = clean.data().iter().map(|&v| (f64::from(v) + rng.normal(0.0, dn)).round().clamp(0.0, 255.0) as u8);
                    let img = Image::from_vec(clean.width(), clean.height(), noisy.collect()).unwrap();
                    match reviewer_point(&img, &assumed, &cam) {
                        Some([_, y, z]) => writeln!(f, "{name} {dn} {d} {:.3} {:.3}", m_to_mm(y), m_to_mm(z)).unwrap(),
                        None => writeln!(f, "{name} {dn} {d} - -").unwrap(),
                    }
                }
            }
        };
        let step = |x: f64, a: f64| ((x - a) / 0.8).clamp(0.0, 1.0);
        let v = |x: f64, d: f64| -d * (1.0 - x.abs() / (5.5 + 1.1 * (d - 3.5))).max(0.0);
        // a channel with a flat bottom, no groove at all
        for w in [3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 15.0] {
            for h in [2.0, 3.0, 5.0, 8.0] {
                go(format!("channel w={w} h={h}"), 20, &[0.0, 10.0, 25.0], 0.0, &|x| -h * step(x, -0.5 * w) * (1.0 - step(x, 0.5 * w)));
            }
        }
        // plates of the same height on both sides
        for d in [3.5, 5.0, 8.0, 12.0] {
            for p in [1.0, 2.0, 3.0, 5.0, -1.0, -2.0, -3.0] {
                for (a, b) in [(0.0, 0.0), (3.0, 3.0), (6.0, 6.0), (10.0, 10.0), (0.0, 6.0), (0.0, 10.0), (3.0, 10.0), (6.0, 12.0), (0.0, 15.0), (15.0, 15.0)] {
                    let hw = 5.5 + 1.1 * (d - 3.5);
                    go(format!("both d={d} p={p} a={a} b={b}"), 3, &[0.0, 25.0], 0.0, &|x| v(x, d) + p * (step(x, hw + a) + step(-x, hw + b)));
                }
            }
        }
        // a low plate under a tilted tool
        for d in [3.5, 5.0, 8.0, 12.0, 15.0] {
            for p in [-1.0, -1.5, -2.0, -2.5, -3.0, 1.0, 1.5, 2.0, 2.5, 3.0] {
                for a in [0.0, 1.0, 2.0, 3.0] {
                    for tilt in [-15.0, -5.0, 0.0, 5.0, 15.0] {
                        let hw = 5.5 + 1.1 * (d - 3.5);
                        go(format!("one d={d} p={p} a={a} t={tilt}"), 3, &[0.0, 25.0], tilt, &|x| v(x, d) + p * step(x, hw + a));
                    }
                }
            }
        }
    }
