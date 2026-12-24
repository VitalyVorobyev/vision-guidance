
    /// Reviewer probe: random surfaces beside a groove at y = c, z = 0.
    #[test]
    fn reviewer_attack() {
        use std::io::Write as _;
        struct R(u64);
        impl R {
            fn u(&mut self) -> f64 {
                self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
                let mut z = self.0;
                z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
                z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
                ((z ^ (z >> 31)) >> 11) as f64 / (1u64 << 53) as f64
            }
            fn r(&mut self, a: f64, b: f64) -> f64 { a + (b - a) * self.u() }
            fn sg(&mut self) -> f64 { if self.u() < 0.5 { -1.0 } else { 1.0 } }
        }
        let n: usize = std::env::var("RN").ok().and_then(|v| v.parse().ok()).unwrap_or(500);
        let noises: Vec<f64> = std::env::var("RDN").unwrap_or("0,25".into()).split(',').map(|v| v.parse().unwrap()).collect();
        let mut f = std::fs::File::create(std::env::var("ROUT").unwrap()).unwrap();
        let assumed = test_calibration();
        let fams = ["one", "both_equal", "both_diff", "strip", "round", "two_step", "slanted", "at_end", "tilted", "z_shape", "skew_v", "none"];
        for (fi, fam) in fams.iter().enumerate() {
            for i in 0..n {
                let mut r = R(((fi as u64) << 32) + i as u64 * 7919 + 1);
                let depth = r.r(2.0, 16.0);
                let hw = (5.5 + 1.1 * (depth - 3.5)).max(4.0);
                let (mut hl, mut hr) = (hw, hw);
                let (mut c, mut tilt, mut turn) = (r.r(-8.0, 8.0), 0.0, r.r(-6.0, 6.0));
                let side = r.sg();
                // steps: (side, start beside the edge, ramp length, rise)
                let mut steps: Vec<(f64, f64, f64, f64)> = vec![];
                let mut slope = (0.0, 0.0, 0.0);
                let p = r.sg() * r.r(0.6, 10.0);
                let g = r.r(0.0, 15.0);
                match *fam {
                    "one" => { steps.push((side, g, 0.8, p)); turn = r.r(-15.0, 15.0); }
                    "both_equal" => { steps.push((1.0, g, 0.8, p)); steps.push((-1.0, r.r(0.0, 15.0), 0.8, p + r.r(-0.4, 0.4))); }
                    "both_diff" => { steps.push((1.0, g, 0.8, p)); steps.push((-1.0, r.r(0.0, 15.0), 0.8, r.sg() * r.r(0.6, 10.0))); }
                    "strip" => { steps.push((side, g, 0.8, p)); steps.push((side, g + r.r(2.0, 14.0), 0.8, -p)); }
                    "round" => { steps.push((side, g, r.r(1.0, 12.0), p)); }
                    "two_step" => { let q = r.sg() * r.r(0.4, 1.6); steps.push((side, g, 0.8, q)); steps.push((side, g + r.r(1.0, 10.0), 0.8, r.sg() * r.r(0.4, 1.6))); }
                    "slanted" => { slope = (side, g, r.sg() * r.r(1.0, 25.0).to_radians().tan()); }
                    "at_end" => { c = side * r.r(20.0, 50.0); steps.push((if r.u() < 0.6 { side } else { -side }, g, 0.8, p)); }
                    "tilted" => { tilt = r.r(-20.0, 20.0); steps.push((side, g, 0.8, p)); }
                    "z_shape" => { steps.push((side, g, 0.8, p)); steps.push((-side, r.r(0.0, 15.0), 0.8, -p * r.r(0.7, 1.3))); }
                    "skew_v" => { hl = hw * r.r(0.4, 1.6); hr = hw * r.r(0.4, 1.6); steps.push((side, g, 0.8, p)); }
                    _ => {}
                }
                let hgt = |v: f64| {
                    let x = m_to_mm(v) - c;
                    let w = if x < 0.0 { hl } else { hr };
                    let mut z = -depth * (1.0 - x.abs() / w).max(0.0);
                    for &(sd, a, ramp, rise) in &steps {
                        let e = if sd < 0.0 { hl } else { hr };
                        let t = ((sd * x - e - a) / ramp).clamp(0.0, 1.0);
                        let t = if *fam == "round" { 0.5 - 0.5 * (std::f64::consts::PI * t).cos() } else { t };
                        z += rise * t;
                    }
                    let e = if slope.0 < 0.0 { hl } else { hr };
                    z += slope.2 * (slope.0 * x - e - slope.1).max(0.0);
                    mm_to_m(z)
                };
                let at = Translation3::new(0.45, mm_to_m(c), 0.0);
                let lean = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), tilt.to_radians());
                let cam = at * lean * at.inverse() * camera_over_the_seam(turn);
                let clean = render_synthetic_profile_image(&assumed, &cam, hgt, &[]);
                for &dn in &noises {
                    let mut rng = vg_core::DeterministicRng::new(1000 + i as u64);
                    let noisy = clean.data().iter().map(|&v| (f64::from(v) + rng.normal(0.0, dn)).round().clamp(0.0, 255.0) as u8);
                    let img = Image::from_vec(clean.width(), clean.height(), noisy.collect()).unwrap();
                    let res = match reviewer_point(&img, &assumed, &cam) {
                        Some([_, y, z]) => format!("{:.3} {:.3}", m_to_mm(y) - c, m_to_mm(z)),
                        None => "- -".into(),
                    };
                    writeln!(f, "{fam} {i} {dn} {res} depth={depth:.2} hl={hl:.1} hr={hr:.1} c={c:.1} tilt={tilt:.1} turn={turn:.1} steps={} slope={:?}",
                        format!("{steps:.1?}").replace(' ', ""), format!("{slope:.2?}").replace(' ', "")).unwrap();
                }
            }
        }
    }
