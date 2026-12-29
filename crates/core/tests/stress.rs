//! A few of the random scenes; there are many more in the example.

#[allow(dead_code)]
#[path = "../examples/stress.rs"]
mod stress;

#[test]
fn random_scenes() {
    for (name, scene) in stress::KINDS {
        assert_eq!(stress::failures(scene, 1000), [0; 0], "{name}");
    }
}
