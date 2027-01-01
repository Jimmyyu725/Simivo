//! Record V2 demos and verify V1 or V2 recordings without overriding their rules.
use simivo_scenes::{
    Command, Formation, Scenario,
    replay::{MAX_BYTES, Recorder, replay},
};
use std::fs::File;
use std::io::{Read, Write};
use std::path::Path;

const SANDBOX: Scenario = Scenario::Sandbox { units: 10_000 };

fn demo(cross: bool) -> Result<(Vec<u8>, String), String> {
    let mut r = Recorder::new(SANDBOX)?;
    let all = Command::Select { a: [0.; 2], b: [3200.; 2] };
    for step in 1..=300 {
        match step {
            1 => {
                r.apply(Command::Jam(true))?;
            }
            8 => {
                assert!(r.apply(Command::Select { a: [320., 320.], b: [720., 720.] })? > 0);
            }
            9 => {
                r.apply(Command::Formation(Formation::Line))?;
                assert!(r.apply(Command::Move { to: [1400., 1150.] })? > 0);
            }
            70 => {
                r.apply(Command::Clear)?;
            }
            80 => {
                r.apply(Command::Jam(false))?;
            }
            90 => {
                r.apply(all)?;
                r.apply(Command::Jam(true))?;
            }
            101 if cross => r.reset(Scenario::City { entities: 10_000, vehicles: 1000 })?,
            102 => {
                r.apply(Command::Jam(false))?;
                r.apply(all)?;
            }
            107 => {
                r.apply(Command::Formation(Formation::Wedge))?;
                r.apply(Command::Move { to: [870., 1230.] })?;
            }
            130 => {
                r.apply(Command::Jam(true))?;
            }
            155 => {
                r.apply(Command::Jam(false))?;
            }
            171 if cross => r.reset(Scenario::Battle { side: 1000, dense: true })?,
            172 if cross => {
                r.apply(all)?;
            }
            173 if cross => {
                let target = r
                    .simulation()
                    .actors()
                    .iter()
                    .find(|a| a.team == 1 && a.visible && a.hp > 0)
                    .ok_or("no opponent")?
                    .id;
                assert!(r.apply(Command::Attack { target })? > 0);
            }
            194 => {
                r.apply(Command::Formation(Formation::Box))?;
                r.apply(Command::Move { to: [930., 1040.] })?;
            }
            271 if cross => r.reset(SANDBOX)?,
            272 => {
                r.apply(Command::Clear)?;
            }
            _ => {}
        }
        r.step()?;
    }
    r.finish()
}

fn save(path: &Path, data: &[u8]) -> std::io::Result<()> {
    let mut f = File::create_new(path)?;
    f.write_all(data)?;
    f.sync_all()
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<_> = std::env::args_os().skip(1).collect();
    if args.len() != 3 {
        return Err("simivo-replay record|record-mixed NEW.rec NEW.csv (v2)\n\
                    simivo-replay replay NAME.rec NEW.csv (v1 or v2)"
            .into());
    }
    let mode = args[0].to_str().ok_or("invalid mode")?;
    let path = Path::new(&args[1]);
    let out = Path::new(&args[2]);
    eprintln!("pid={} mode={mode}", std::process::id());
    if path == out || out.try_exists()? {
        return Err("trace path must be new".into());
    }
    let (tape, csv) = match mode {
        "record" | "record-mixed" => {
            let (tape, csv) = demo(mode == "record-mixed")?;
            save(path, &tape)?;
            (tape, csv)
        }
        "replay" => {
            let mut tape = Vec::new();
            File::open(path)?.take((MAX_BYTES + 1) as u64).read_to_end(&mut tape)?;
            let csv = replay(&tape)?;
            (tape, csv)
        }
        _ => return Err("unknown mode".into()),
    };
    let header = tape.split(|&b| b == b'\n').next().unwrap_or_default();
    let format = std::str::from_utf8(header)?;
    save(out, csv.as_bytes())?;
    eprintln!("format={format}");
    println!("verified steps={}", csv.lines().count() - 1);
    Ok(())
}
