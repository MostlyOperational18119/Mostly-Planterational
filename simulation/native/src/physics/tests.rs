use super::*;
const HULL: [[f64; 2]; 4] = [[-7.7, -7.125], [7.7, -7.125], [7.7, 7.125], [-7.7, 7.125]];
const IDLE: [f64; 11] = [
    0.,
    0.,
    0.,
    0.,
    INTAKE_UP,
    RAMP_UP,
    1.,
    0.,
    0.,
    GATE_CLOSED,
    0.,
];
fn field(pos: [f64; 2], a: f64, n: usize) -> Field {
    Field::new(&HULL, pos, a, false, n, 290.).unwrap()
}
fn run(f: &mut Field, n: usize, cmd: [f64; 11]) {
    for _ in 0..n {
        f.step(&cmd);
    }
}
fn shot(rpm: f64, transfer: f64, open: bool) -> [f64; 11] {
    let mut o = IDLE;
    o[7] = rpm / 4350.;
    o[8] = transfer;
    if open {
        o[9] = GATE_OPEN
    }
    o
}

#[test]
fn practice_loads() {
    for (count, nectar) in [(3, false), (2, true), (8, false)] {
        let mut f = field([24., 24.], 0., 0);
        if count == 8 {
            for i in 24..27 {
                f.place(
                    i,
                    DVec3::new(20. + 5. * (i % 3) as f64, 40., 1.8),
                    DVec2::ZERO,
                );
            }
        }
        run(&mut f, 150, IDLE);
        for _ in 1..count {
            assert!(f.feed(false, nectar));
            run(&mut f, 300, IDLE);
        }
        run(&mut f, 2500, IDLE);
        assert!((f.hive_angle(false) - PI / 6.).abs() < 0.002);
        assert!(f.feed(false, nectar));
        run(&mut f, 3300, IDLE);
        for blue in [false, true] {
            assert!((f.hive_angle(blue) + PI / 6.).abs() < 0.002);
        }
    }
}
#[test]
fn damper_slows_arrival() {
    fn speed(d: f64) -> f64 {
        let mut f = field([24., 24.], 0., 0);
        f.damper = d;
        run(&mut f, 150, IDLE);
        for _ in 0..3 {
            assert!(f.feed(true, false));
            run(&mut f, 300, IDLE)
        }
        for _ in 0..2500 {
            f.step(&IDLE);
            if f.q(21) > 29f64.to_radians() {
                return f.v(21);
            }
        }
        panic!("HIVE did not tip")
    }
    assert!(speed(290.) < speed(0.))
}
#[test]
fn rejects_intersections() {
    for pos in [
        [72., 80.],
        [48.6, 134.],
        [95.4, 10.],
        [10., 48.6],
        [134., 95.4],
    ] {
        assert!(Field::new(&HULL, pos, 0., false, 0, 290.).is_err());
    }
}
#[test]
fn heading_rotates_drive() {
    let mut f = field([24., 24.], PI / 2., 0);
    let mut o = IDLE;
    o[0] = 0.4;
    run(&mut f, 250, o);
    let [x, y, h, vx, vy, _] = f.state();
    assert!(
        (x - 24.).abs() < 0.01
            && y > 32.
            && (h - PI / 2.).abs() < 0.001
            && vx.abs() < 0.01
            && vy > 25.
    );
}
#[test]
fn strafe_coasts() {
    let mut f = field([24., 24.], 0., 0);
    let mut o = IDLE;
    o[1] = 0.5;
    run(&mut f, 100, o);
    let before = f.state();
    f.step(&IDLE);
    assert!(f.state()[1] > before[1] && f.state()[4] < before[4]);
}
#[test]
fn ramp_stops_at_flower() {
    // Deploying this close swings the lip onto the stacked Pollen, which stop
    // it well short of lowered and push the robot back, clear of the base.
    let mut f = field([14.8, 48.6], PI, 0);
    let mut o = IDLE;
    o[3] = 0.8;
    o[5] = RAMP_DOWN;
    let mut hits = BTreeSet::new();
    for _ in 0..450 {
        hits.extend(f.step(&o));
    }
    assert!(f.q(5) > 1. && f.held.is_empty());
    assert!(f.state()[0] > 14.8 && hits.is_empty(), "{hits:?}");
}
#[test]
fn nectar_requires_correct_color_and_height() {
    let mut f = field([24., 24.], PI, 0);
    let i = f.supply_id(true, true).unwrap();
    f.supply.remove(&i);
    f.place(i, DVec3::new(14., 24., 1.8), DVec2::ZERO);
    let mut o = IDLE;
    o[3] = 0.8;
    o[4] = INTAKE_NECTAR;
    run(&mut f, 300, o);
    assert!(f.held.is_empty());
    f.blue = true;
    o[4] = INTAKE_POLLEN;
    run(&mut f, 250, o);
    assert!(f.held.is_empty());
    o[4] = INTAKE_NECTAR;
    run(&mut f, 300, o);
    assert_eq!(f.held, [i]);
    assert!(!f.store(16, false));
    run(&mut f, 600, shot(2450., 0.75, true));
    assert_eq!(f.shots, 0);
}
#[test]
fn roller_must_touch_pollen() {
    for x in [14., 11.6] {
        let mut f = field([24., 24.], PI, 0);
        f.place(16, DVec3::new(x, 24., 1.4), DVec2::ZERO);
        let mut o = IDLE;
        o[3] = 0.8;
        o[4] = INTAKE_POLLEN;
        run(&mut f, 100, o);
        assert!(f.held.is_empty() && (0.5..1.5).contains(&f.q(3)) && f.q(4) < 0.);
        run(&mut f, 180, o);
        assert_eq!(f.held.contains(&16), x == 14.);
        o[3] = -0.6;
        run(&mut f, 120, o);
        assert!(f.held.is_empty() && f.v(4) > 0.);
    }
}
#[test]
fn pinch_loads_flywheel() {
    let mut f = field([16., 84.75], 0., 1);
    let i = f.held[0];
    let mut p = f.ball(i);
    let mut rpm = 0.;
    let mut contacts = BTreeSet::new();
    for j in 0..900 {
        f.step(&shot(2450., 0.75, j >= 700));
        for &[a, b] in &f.contacts {
            if a == f.pieces[i] {
                contacts.insert(b);
            }
            if b == f.pieces[i] {
                contacts.insert(a);
            }
        }
        let next = f.ball(i);
        assert!(next.distance(p) * IN < 0.014);
        p = next;
        if j == 699 {
            assert_eq!(f.shots, 0);
            rpm = f.rpm();
        }
        if f.shots > 0 {
            break;
        }
    }
    for name in ["stop", "flywheel", "feed0", "counter2"] {
        let id = unsafe { sim_geom(f.model.0, CString::new(name).unwrap().as_ptr()) };
        assert!(contacts.contains(&id), "{name}");
    }
    assert!(f.rpm() < rpm - 100.);
    assert_eq!(f.shots, 1);
    run(&mut f, 900, shot(2450., 0.75, true));
    let p = f.ball(i);
    assert!((60.0..65.).contains(&p.x) && (48.0..53.).contains(&p.z));
    assert!((f.rpm() - 2450.).abs() < 2.);
}
#[test]
fn launch_follows_intake_even_away_from_hive() {
    for a in [0., PI] {
        let mut f = field([124., 84.75], a, 1);
        let i = f.held[0];
        run(&mut f, 700, shot(2450., 0.75, false));
        let p = f.ball(i);
        run(&mut f, 210, shot(2450., 0.75, true));
        let d = f.ball(i) - p;
        assert!(a.cos() * d.x > 12. && d.y.abs() < 0.5 && d.z > 10.);
        assert!((f.geom(f.rubber).x - p.x) * d.x > 0.);
    }
}
#[test]
fn feed_waits_for_space() {
    let mut f = field([16., 84.75], 0., 0);
    assert!(f.store(16, false));
    assert!(!f.store(18, false));
    run(&mut f, 200, shot(2450., 0.75, false));
    assert!(f.store(18, false));
}
#[test]
fn unpowered_jam_and_slow_shot() {
    for rpm in [0., 1500.] {
        let mut f = field([16., 84.75], 0., 1);
        let i = f.held[0];
        run(
            &mut f,
            if rpm == 0. { 600 } else { 700 },
            shot(rpm, 0.75, rpm == 0.),
        );
        assert_eq!(f.shots, 0);
        run(
            &mut f,
            900,
            shot(if rpm == 0. { 4350. } else { rpm }, 0.75, true),
        );
        assert_eq!(f.shots, 1);
        assert!(f.ball(i).z < 2.);
    }
}
#[test]
fn gate_alone_does_not_feed() {
    let mut f = field([16., 84.75], 0., 4);
    run(&mut f, 700, shot(2450., 0.75, false));
    assert_eq!(f.shots, 0);
    run(&mut f, 300, shot(2450., 0., true));
    assert_eq!(f.held.len(), 4);
    run(&mut f, 700, shot(2450., 0.75, true));
    assert_eq!(f.shots, 4);
}
#[test]
fn gate_cannot_recall_departing_pollen() {
    for (ticks, expected) in [(15, 0), (60, 1)] {
        let mut f = field([16., 84.75], 0., 1);
        for j in 0..1100 {
            let open = (700..700 + ticks).contains(&j);
            f.step(&shot(2450., if open { 0.75 } else { 0.3 }, open));
        }
        assert_eq!(f.shots, expected);
    }
}
#[test]
fn flight_inherits_lateral_velocity() {
    let mut f = field([16., 84.75], 0., 1);
    let i = f.held[0];
    for j in 0..900 {
        let mut o = shot(2450., 0.75, j >= 700);
        o[1] = 0.30; // establish motion above lateral breakaway
        f.step(&o);
        if f.shots > 0 {
            break;
        }
    }
    let vy = f.v(BALL + 6 * i as i32 + 1);
    assert_eq!(f.shots, 1);
    assert!(vy > 0.2 && (vy - f.v(1)).abs() < 0.06);
}

#[test]
fn breakaway_is_in_robot_axes_and_rolling_needs_less_power() {
    for sign in [-1., 1.] {
        let mut f = field([30., 30.], PI / 2., 0);
        let mut o = IDLE;
        o[1] = sign * 0.12;
        run(&mut f, 200, o);
        assert!((f.state()[0] - 30.).abs() < 0.01);
        o[1] = sign * 0.35;
        run(&mut f, 150, o);
        assert!(-sign * f.state()[3] > 13.);
        o[1] = sign * 0.12;
        run(&mut f, 200, o);
        assert!(-sign * f.state()[3] > 2.);
        o[1] = -sign * 0.35;
        run(&mut f, 250, o);
        assert!(sign * f.state()[3] > 13.);
    }
}

#[test]
fn float_rolls_farther_than_brake() {
    let travel = |brake| {
        let mut f = field([24., 24.], 0., 0);
        let mut o = IDLE;
        o[0] = 0.4;
        run(&mut f, 300, o);
        let x = f.state()[0];
        f.drive.brake = brake;
        run(&mut f, 400, IDLE);
        assert!(f.state()[3].abs() < 0.01);
        f.state()[0] - x
    };
    let (float, brake) = (travel(false), travel(true));
    assert!((float - 6.9).abs() < 0.8, "{float}");
    assert!((brake - 3.).abs() < 0.6, "{brake}");
}

/// Deploys the ramp at `ramp` well short of a flower, then creeps in with the
/// intake running until the robot's centre is `stop` in from the wall and
/// dwells. Returns the obstacles hit and the Pollen held.
fn approach_flower(flower: usize, ramp: f64, stop: f64) -> (BTreeSet<&'static str>, usize) {
    approach_flower_with_arm(flower, INTAKE_UP, ramp, stop)
}
fn approach_flower_with_arm(
    flower: usize,
    arm: f64,
    ramp: f64,
    stop: f64,
) -> (BTreeSet<&'static str>, usize) {
    // back-flower faces +x, flower (alliance wall) faces -y.
    let (pos, heading) = [([24., 48.6], PI), ([48.6, 120.], PI / 2.)][flower];
    let along = |f: &Field| {
        if flower == 0 {
            f.state()[0]
        } else {
            144. - f.state()[1]
        }
    };
    let mut f = field(pos, heading, 0);
    let mut o = IDLE;
    o[4] = arm;
    o[5] = ramp;
    let mut hits = BTreeSet::new();
    run(&mut f, 500, o);
    o[3] = 0.8;
    o[0] = 0.18;
    for _ in 0..5000 {
        if along(&f) <= stop {
            break;
        }
        hits.extend(f.step(&o));
    }
    o[0] = 0.;
    for _ in 0..1500 {
        hits.extend(f.step(&o));
    }
    (hits, f.held.len())
}
const FLOWER_RAMP: f64 = 0.02;
#[test]
fn ramp_lip_clears_flower_plate_and_takes_pollen() {
    // PlannedRoutine.FLOWER_RAMP_POSITION, ending inside the window the Java
    // test checks: chassis short of the base, lip short of the rear support.
    for flower in [0, 1] {
        let (hits, held) = approach_flower(flower, FLOWER_RAMP, 15.3);
        assert!(hits.is_empty(), "{hits:?}");
        assert!(held >= 1);
        // Lowering the intake arm blocks the flower approach instead of collecting.
        assert_eq!(
            approach_flower_with_arm(flower, INTAKE_POLLEN, FLOWER_RAMP, 15.3).1,
            0
        );
    }
}
#[test]
fn low_ramp_or_overtravel_hits_flower() {
    let name = ["back-flower", "flower"];
    for flower in [0, 1] {
        // Ramp fully lowered: the lip catches the front plate.
        let hits = approach_flower(flower, RAMP_DOWN, 15.3).0;
        assert!(hits.contains(name[flower]), "{hits:?}");
        // Correct ramp, driven too far: the lip reaches the rear support.
        assert!(approach_flower(flower, FLOWER_RAMP, 13.5)
            .0
            .contains(name[flower]));
        // Ramp folded, driven too far: the chassis meets the base.
        assert!(approach_flower(flower, RAMP_UP, 13.5)
            .0
            .contains(name[flower]));
    }
}
