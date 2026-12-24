
    fn reviewer_point(img: &Image<u8>, assumed: &AssumedCalibration, cam: &Isometry3<f64>) -> Option<[f64; 3]> {
        LaserSeamTracker::new(LaserSeamTrackerConfig::default()).extract(img, assumed, cam, Some(&ALONG_X)).unwrap().observation?.seam.map(|s| s.point_world_m)
    }
