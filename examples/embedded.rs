//! A headless Bevy schedule and a Simivo orbit using just the simivo dependency.

use simivo::bevy::{
    app::{App, Update},
    ecs::prelude::Query,
    math::DVec3,
    transform::components::Transform,
};
use simivo::orbit::Conic;

fn main() {
    let radius = 1_000.0;
    let orbit = Conic::from_state(1.0e7, DVec3::X * radius, DVec3::Y * 100.0, 0.0).expect("circular orbit");
    let mut app = App::new();
    let body = app.world_mut().spawn(Transform::default()).id();
    let mut step = 0;
    app.add_systems(Update, move |mut bodies: Query<&mut Transform>| {
        step += 1;
        let time = orbit.period() * f64::from(step) / 4.0;
        bodies.single_mut().unwrap().translation = orbit.position(time).as_vec3();
    });

    for direction in [DVec3::Y, -DVec3::X, -DVec3::Y, DVec3::X] {
        app.update();
        let position = app.world().get::<Transform>(body).unwrap().translation;
        assert!(position.as_dvec3().distance(direction * radius) < 0.001);
        println!("x={:.1} m  y={:.1} m", position.x, position.y);
    }
}

#[test]
fn one_revolution_uses_four_updates() {
    main();
}
