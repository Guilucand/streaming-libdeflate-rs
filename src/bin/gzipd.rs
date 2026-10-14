use std::fs::File;
use std::io::{BufWriter, Read, Write};
use std::path::PathBuf;
use streaming_libdeflate_rs::{decompress_file_buffered_callback, LibdeflateGzipPushDecompressor};
use structopt::StructOpt;

const BUFFER_SIZE: usize = 1024 * 512;

#[derive(StructOpt)]
struct GzipParams {
    input: PathBuf,
    output: Option<PathBuf>,
    #[structopt(short)]
    simulate: bool,
    /// Read the input in chunks of this size and push them to the decompressor
    #[structopt(short = "p", long = "push")]
    push_chunk: Option<usize>,
}

fn decompress(
    input: PathBuf,
    push_chunk: Option<usize>,
    mut func: impl FnMut(&[u8]) -> Result<(), ()>,
) {
    let Some(chunk_size) = push_chunk else {
        decompress_file_buffered_callback(input, func, BUFFER_SIZE).unwrap();
        return;
    };

    let mut read_file = File::open(input).unwrap();
    let mut decompressor = LibdeflateGzipPushDecompressor::new(BUFFER_SIZE);
    let mut chunk = vec![0; chunk_size];
    loop {
        let count = read_file.read(&mut chunk).unwrap();
        if count == 0 {
            break;
        }
        decompressor.push(&chunk[..count], &mut func).unwrap();
    }
    decompressor.finish(func).unwrap();
}

fn main() {
    let params: GzipParams = GzipParams::from_args();

    if params.simulate {
        decompress(params.input, params.push_chunk, move |_| Ok(()));
    } else {
        let mut write_file = BufWriter::new(
            File::create(
                params
                    .output
                    .unwrap_or_else(|| params.input.with_extension("")),
            )
            .unwrap(),
        );

        decompress(params.input, params.push_chunk, move |data| {
            write_file.write_all(data).map_err(|_| ())
        });
    };
}
