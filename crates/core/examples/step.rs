//! Prints a summary of a STEP file and optionally writes its chunks into a directory.
use gerasim_core::step::Model;
fn main() {
    let args: Vec<String> = std::env::args().collect();
    let text = std::fs::read(&args[1]).unwrap();
    let t = std::time::Instant::now();
    let m = Model::parse(text).unwrap();
    let detail = |c: &&Vec<u32>| m.items[c[0] as usize].detail;
    let faces = |d: bool| m.items.iter().filter(|i| i.detail == d).map(|i| i.faces).sum::<u32>();
    let placed: usize = m
        .nodes
        .iter()
        .flat_map(|n| &n.items)
        .filter(|&&i| !m.items[i as usize].detail)
        .map(|&i| m.items[i as usize].faces as usize)
        .sum();
    println!(
        "{}: {:?}, nodes {}, items {} (colored {}, with face colors {}), chunks {} (primary {}), faces: primary {} (placed {placed}), detail {}, \
         size {:.1}, tolerance {:.4}, detail thickness {}",
        args[1],
        t.elapsed(),
        m.nodes.len(),
        m.items.len(),
        m.items.iter().filter(|i| i.color.is_some()).count(),
        m.items.iter().filter(|i| !i.face_colors.is_empty()).count(),
        m.chunks.len(),
        m.chunks.iter().filter(|c| !detail(c)).count(),
        faces(false),
        faces(true),
        m.extent().1 - m.extent().0,
        m.suggested_tolerance(),
        m.detail_thickness
    );
    if std::env::var("TREE").is_ok() {
        for (i, n) in m.nodes.iter().enumerate() {
            let faces: u32 = n.items.iter().map(|&i| m.items[i as usize].faces).sum();
            println!(
                "{i} <- {:?} {:?} items {} faces {faces} at {:.2}",
                n.parent,
                n.name,
                n.items.len(),
                n.placement.w_axis.truncate()
            );
        }
    }
    if let Some(dir) = args.get(2) {
        let t = std::time::Instant::now();
        let mut total = 0;
        for (i, c) in m.chunks.iter().enumerate() {
            let data = m.extract(c);
            total += data.len();
            let shapes: u32 = c.iter().map(|&i| m.items[i as usize].shapes).sum();
            let kind = if m.items[c[0] as usize].solid { "solid" } else { "shell" };
            let d = if detail(&c) { "d" } else { "p" };
            std::fs::write(format!("{dir}/{i:04}-{d}-{kind}-{shapes}.step"), data).unwrap();
        }
        println!("  wrote {:.1} MB in {:?}", total as f64 / 1e6, t.elapsed());
    }
}
