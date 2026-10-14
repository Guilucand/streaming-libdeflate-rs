# Streaming libdeflate RIIR

A rewrite in rust of the libdeflate library (https://github.com/ebiggers/libdeflate)
that supports I/O data streaming. At the moment only the decompression part is implemented

## Usage

Decompressing a gzip file, possibly made of multiple members:

```rust
use streaming_libdeflate_rs::decompress_file_buffered_callback;

decompress_file_buffered_callback("reads.fa.gz", |data| {
    // `data` is the next chunk of decompressed output
    Ok(())
}, 1024 * 512)?;
```

Pushing compressed data as it arrives, for example from a socket or another reader:

```rust
use streaming_libdeflate_rs::LibdeflateGzipPushDecompressor;

let mut decompressor = LibdeflateGzipPushDecompressor::new(1024 * 512);
for chunk in compressed_chunks {
    decompressor.push(chunk, |data| Ok(()))?;
}
decompressor.finish(|data| Ok(()))?;
```

For finer control, `push_input` (or `input_space_mut` + `commit_input`) buffers compressed
data and `decompress` reports what it needs next:

- `MoreData`: the output buffer is full, read `pending_output()` and `consume_output()`;
- `NeedInput`: the buffered input is used up, push more or call `finish_input()`
  (pending output may be present and can be consumed);
- `EndOfStream`: the input is finished and all of it has been decoded.
