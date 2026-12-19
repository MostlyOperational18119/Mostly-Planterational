use anyhow::{bail, Context, Result};
use csv::{ReaderBuilder, WriterBuilder};
use ndarray::Array2;
use ndarray_npy::{NpzReader, NpzWriter};
use serde_json::{json, Value};
use std::{
    fs::File,
    path::{Path, PathBuf},
};

const COLUMNS: [&str; 18] = [
    "seconds",
    "x_in",
    "y_in",
    "heading_rad",
    "vx_ips",
    "vy_ips",
    "omega",
    "forward",
    "strafe",
    "turn",
    "intake",
    "servo",
    "ramp",
    "active",
    "odom_x_in",
    "odom_y_in",
    "odom_heading_rad",
    "contact",
];
const GAME_SIZE: usize = 171;

#[derive(Clone, Default, Debug)]
pub struct Frame {
    pub row: [f64; 17],
    pub contact: String,
    pub mirror: Option<[f32; 32]>,
    pub game: Vec<f32>,
    pub mechanism: Option<[f32; 3]>,
    pub outtake: Option<[f32; 6]>,
    pub rotors: Vec<f32>,
    pub drive: Option<[f32; 6]>,
}
#[derive(Clone, Debug)]
pub struct Recording {
    pub meta: Value,
    pub frames: Vec<Frame>,
}

fn side(path: &Path, suffix: &str) -> PathBuf {
    path.with_extension(suffix)
}
fn rows<T>(
    frames: &[Frame],
    f: impl Fn(&Frame) -> Option<&[T]>,
    width: usize,
    name: &str,
) -> Result<Array2<T>>
where
    T: Copy,
{
    let mut v = Vec::with_capacity(frames.len() * width);
    for (i, frame) in frames.iter().enumerate() {
        let r = f(frame).with_context(|| format!("missing {name} at frame {i}"))?;
        if r.len() != width {
            bail!("invalid {name} shape at frame {i}");
        }
        v.extend_from_slice(r);
    }
    Array2::from_shape_vec((frames.len(), width), v).context("invalid array shape")
}
impl Recording {
    pub fn load(path: &Path) -> Result<Self> {
        let mut meta: Value =
            serde_json::from_reader(File::open(side(path, "json"))?).context("reading metadata")?;
        let mut rdr = ReaderBuilder::new()
            .has_headers(true)
            .flexible(false)
            .from_path(path)?;
        let headers = rdr.headers()?.clone();
        if headers.iter().ne(COLUMNS) {
            bail!("unexpected replay header");
        }
        let mut frames: Vec<Frame> = Vec::new();
        for (n, record) in rdr.records().enumerate() {
            let r = record.context("reading CSV row")?;
            if r.len() != 18 {
                bail!("invalid CSV row {n}")
            };
            let mut row = [0f64; 17];
            for i in 0..17 {
                row[i] = r[i]
                    .parse()
                    .with_context(|| format!("invalid number in row {n}, column {i}"))?;
            }
            if !row.iter().all(|x| x.is_finite())
                || row[0] < 0.
                || frames.last().is_some_and(|prev| prev.row[0] > row[0])
            {
                bail!("invalid replay sample {n}");
            }
            frames.push(Frame {
                row,
                contact: r[17].to_owned(),
                ..Frame::default()
            });
        }
        if let Some(ver) = meta.get("game_version") {
            if ver.as_i64() != Some(1) {
                bail!("unsupported game recording version")
            }
            let mut npz =
                NpzReader::new(File::open(side(path, "game.npz"))?).context("opening game NPZ")?;
            let game: Array2<f32> = npz.by_name("frames").context("reading game frames")?;
            if game.shape() != [frames.len(), GAME_SIZE] {
                bail!("incompatible game recording or mismatched replay files")
            }
            for (frame, values) in frames.iter_mut().zip(game.rows()) {
                frame.game = values.to_vec();
            }
            let arrays = npz.names()?;
            for (key, width) in [
                ("mechanism", 3),
                ("outtake", 6),
                ("rotors", 13),
                ("drive", 6),
                ("mirror", 32),
            ] {
                if !arrays.iter().any(|k| k == key) {
                    continue;
                }
                let a: Array2<f32> = npz.by_name(key)?;
                if a.shape() != [frames.len(), width] {
                    bail!("Mismatched {key} recording")
                }
                for (f, r) in frames.iter_mut().zip(a.rows()) {
                    match key {
                        "mirror" => f.mirror = Some(std::array::from_fn(|i| r[i])),
                        "drive" => f.drive = Some([r[0], r[1], r[2], r[3], r[4], r[5]]),
                        "mechanism" => f.mechanism = Some([r[0], r[1], r[2]]),
                        "outtake" => f.outtake = Some([r[0], r[1], r[2], r[3], r[4], r[5]]),
                        _ => {
                            if f.outtake.is_none() {
                                bail!("missing outtake data for rotor recording")
                            }
                            f.rotors = r.to_vec()
                        }
                    }
                }
            }
            meta.as_object_mut().unwrap().remove("game_version");
        } else if let Some(g) = meta.get("game").and_then(Value::as_array) {
            if g.len() != frames.len() {
                bail!("Mismatched legacy game recording")
            };
            for (f, row) in frames.iter_mut().zip(g) {
                let vals = row.as_array().context("invalid legacy game row")?;
                if vals.len() != GAME_SIZE {
                    bail!("invalid legacy game shape")
                };
                f.game = vals
                    .iter()
                    .map(|v| v.as_f64().map(|x| x as f32).context("invalid game value"))
                    .collect::<Result<_>>()?;
            }
        }
        Ok(Self { meta, frames })
    }
    pub fn save(&self, path: &Path) -> Result<()> {
        let mut meta = self.meta.clone();
        let game = rows(&self.frames, |f| Some(f.game.as_slice()), GAME_SIZE, "game")?;
        let mech = rows(
            &self.frames,
            |f| f.mechanism.as_ref().map(|a| a.as_slice()),
            3,
            "mechanism",
        )?;
        let out = rows(
            &self.frames,
            |f| f.outtake.as_ref().map(|a| a.as_slice()),
            6,
            "outtake",
        )?;
        let rotors = rows(&self.frames, |f| Some(f.rotors.as_slice()), 13, "rotors")?;
        let mut npz = NpzWriter::new_compressed(File::create(side(path, "game.npz"))?);
        npz.add_array("frames", &game)?;
        npz.add_array("mechanism", &mech)?;
        npz.add_array("outtake", &out)?;
        npz.add_array("rotors", &rotors)?;
        if self.frames.iter().any(|f| f.drive.is_some()) {
            let drive = rows(
                &self.frames,
                |f| f.drive.as_ref().map(|a| a.as_slice()),
                6,
                "drive",
            )?;
            npz.add_array("drive", &drive)?;
        }
        if self.frames.first().is_some_and(|f| f.mirror.is_some()) {
            let mirror = rows(
                &self.frames,
                |f| f.mirror.as_ref().map(|m| m.as_slice()),
                32,
                "mirror",
            )?;
            npz.add_array("mirror", &mirror)?;
        }
        npz.finish()?;
        meta.as_object_mut()
            .context("metadata must be a JSON object")?
            .insert("game_version".into(), json!(1));
        serde_json::to_writer(File::create(side(path, "json"))?, &meta)?;
        let mut w = WriterBuilder::new().from_path(path)?;
        w.write_record(COLUMNS)?;
        for f in &self.frames {
            let mut r = f.row.iter().map(ToString::to_string).collect::<Vec<_>>();
            r.push(f.contact.clone());
            w.write_record(r)?;
        }
        w.flush()?;
        Ok(())
    }
}
#[test]
fn replay_round_trip() -> Result<()> {
    let folder = std::env::temp_dir().join(format!("field-replay-{}", std::process::id()));
    std::fs::create_dir_all(&folder)?;
    let path = folder.join("test.csv");
    let frame = Frame {
        game: vec![1.; GAME_SIZE],
        mirror: Some([16777215.; 32]),
        rotors: vec![0.; 13],
        mechanism: Some([2., 2.1, 1.]),
        outtake: Some([1.; 6]),
        contact: "back,flower".into(),
        ..Frame::default()
    };
    let mut rec = Recording {
        frames: vec![frame],
        meta: json!({"scenario":"test"}),
    };
    rec.save(&path)?;
    let loaded = Recording::load(&path)?;
    assert_eq!(loaded.meta, rec.meta);
    let f = &loaded.frames[0];
    assert_eq!(f.game, rec.frames[0].game);
    assert_eq!(f.mirror, rec.frames[0].mirror);
    assert_eq!(f.mechanism, rec.frames[0].mechanism);
    assert_eq!(f.contact, "back,flower");
    assert_eq!(f.rotors.len(), 13);
    assert_eq!(f.drive, None);
    rec.frames[0].drive = Some([11.8, 1., -0.4, 0.4, 0.4, -0.4]);
    rec.save(&path)?;
    assert_eq!(Recording::load(&path)?.frames[0].drive, rec.frames[0].drive);
    rec.frames[0].rotors.pop();
    assert!(rec.save(&path).is_err());
    std::fs::remove_dir_all(folder)?;
    Ok(())
}
