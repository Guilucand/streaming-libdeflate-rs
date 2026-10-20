// #![cfg_attr(debug_assertions, deny(warnings))]
pub mod bitstream;

pub(crate) mod block_finder;
pub mod decode_blocks;
pub mod decompress_deflate;
pub mod decompress_gzip;
mod decompress_utils;
mod deflate_constants;
mod gzip_constants;
pub mod streams;
pub mod unchecked;

#[macro_use]
extern crate static_assertions;

use crate::decompress_deflate::{
    HuffmanDecodeStruct, OutStreamResult, FAST_TABLESIZE, LITLEN_SUBTABLESIZE, LITLEN_TABLESIZE,
    MAX_WRITE, OFFSET_SUBTABLESIZE, OFFSET_TABLESIZE,
};
use crate::decompress_gzip::LibdeflateGzipDecompressor;
use crate::decompress_utils::fast_decode_entry::FastDecodeEntry;
use crate::deflate_constants::DEFLATE_MAX_NUM_SYMS;
use crate::streams::deflate_chunked_buffer_input::DeflateChunkedBufferInput;
use crate::streams::deflate_chunked_buffer_output::DeflateChunkedBufferOutput;
use crate::unchecked::UncheckedArray;
use std::fs::File;
use std::io::{self, Read};
use std::mem::size_of;
use std::path::Path;

/*
 * The main DEFLATE decompressor structure.  Since this implementation only
 * supports full buffer decompression, this structure does not store the entire
 * decompression state, but rather only some arrays that are too large to
 * comfortably allocate on the stack.
 */
pub struct LibdeflateDecodeTables {
    pub(crate) huffman_decode: HuffmanDecodeStruct,
    pub(crate) litlen_decode_table: UncheckedArray<FastDecodeEntry, LITLEN_TABLESIZE>,

    pub(crate) offset_decode_table: UncheckedArray<FastDecodeEntry, OFFSET_TABLESIZE>,

    pub(crate) fast_decode_table: UncheckedArray<FastDecodeEntry, FAST_TABLESIZE>,

    pub(crate) litlen_decode_subtable: UncheckedArray<FastDecodeEntry, LITLEN_SUBTABLESIZE>,
    pub(crate) offset_decode_subtable: UncheckedArray<FastDecodeEntry, OFFSET_SUBTABLESIZE>,

    /* used only during build_decode_table() */
    pub(crate) sorted_syms: UncheckedArray<u16, DEFLATE_MAX_NUM_SYMS>,
    pub(crate) static_codes_loaded: bool,
}

/* Error returned by a decompressor call. */
#[derive(Debug)]
pub enum LibdeflateError {
    /* Decompressed failed because the compressed data was invalid, corrupt,
     * or otherwise unsupported.  */
    BadData = 1,

    /* A NULL 'actual_out_nbytes_ret' was provided, but the data would have
     * decompressed to fewer than 'out_nbytes_avail' bytes.  */
    ShortOutput = 2,

    /* The data would have decompressed to more than 'out_nbytes_avail'
     * bytes.  */
    InsufficientSpace = 3,
}

/* Result of a decompressor resume call. */
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum LibdeflateDecompressResult {
    /// The output buffer holds pending output that must be consumed to continue.
    MoreData,
    /// The buffered input is used up and its end was not signaled: push more input, or finish
    /// it. Pending output may be present and can be consumed. Never returned by pull inputs.
    NeedInput,
    EndOfStream,
}

pub trait DeflateInput {
    const MAX_LOOK_BACK: usize = size_of::<usize>() * 2;
    const MAX_OVERREAD: usize = size_of::<usize>() * 2;

    unsafe fn get_le_word_no_advance(&mut self) -> usize;
    fn move_stream_pos<const REFILL: bool>(&mut self, amount: isize);
    fn get_stream_pos_mut(&mut self) -> &mut usize;
    fn tell_stream_pos(&self) -> usize;
    // Global position one past the last valid input byte buffered so far
    fn tell_stream_end(&self) -> usize;
    fn read<const REFILL: bool>(&mut self, out_data: &mut [u8]) -> usize;
    // Try to have at least `Self::MAX_OVERREAD` bytes of valid data after the current position
    fn ensure_overread_length(&mut self);
    // Check if the stream buffer has at least Self::MAX_OVERREAD bytes of valid data after the
    // current position, also at eof: an instruction decoded from there cannot run past the end
    fn has_readable_overread(&self) -> bool;
    // Number of valid bytes after the current position, without refilling
    fn available(&self) -> usize;
    // Whether no more input will arrive, so the buffered data is the end of the stream
    fn is_eof(&self) -> bool;
    // Try to have at least `n` valid bytes after the current position, refilling if the input
    // has a source. Fails only at the end of the stream, or when a push input needs more data.
    fn ensure_available(&mut self, n: usize) -> bool;
    #[inline(always)]
    fn read_byte<const REFILL: bool>(&mut self) -> u8 {
        let mut byte = [0];
        self.read::<REFILL>(&mut byte);
        byte[0]
    }

    #[inline(always)]
    fn read_le_u16<const REFILL: bool>(&mut self) -> u16 {
        let mut bytes = [0, 0];
        self.read::<REFILL>(&mut bytes);
        u16::from_le_bytes(bytes)
    }

    #[inline(always)]
    fn read_le_u32<const REFILL: bool>(&mut self) -> u32 {
        let mut bytes = [0, 0, 0, 0];
        self.read::<REFILL>(&mut bytes);
        u32::from_le_bytes(bytes)
    }
}

pub trait DeflateOutput {
    const MAX_LOOK_BACK: usize = 32768;
    const OVERWRITE_MAX: usize = 16;

    fn has_writable_length(&mut self, length: usize) -> bool;

    fn get_output_ptr(&mut self) -> *mut u8;
    unsafe fn set_output_ptr(&mut self, ptr: *mut u8);

    fn pending_output(&self) -> &[u8];
    fn consume_output(&mut self, consumed_offset: usize);
    fn increase_buffer_size(&mut self, additional: usize);
    fn finish_member(&mut self) -> Result<OutStreamResult, ()>;

    /// Whether `on_lz_copy` is called at all. Implementations that record matches set
    /// this to true; the default keeps the copy loop identical to the unhooked one at
    /// every optimisation level.
    const TRACK_LZ: bool = false;

    /// Called once for every LZ77 match right before it is copied (only when `TRACK_LZ`
    /// is true), with `dst` the destination pointer (after the entry's literals),
    /// `distance` the back-reference distance and `len` the match length. `len` is 0 for
    /// literal-only entries.
    #[inline(always)]
    fn on_lz_copy(&mut self, _dst: *const u8, _distance: usize, _len: usize) {}
}

pub fn libdeflate_alloc_decode_tables() -> LibdeflateDecodeTables {
    LibdeflateDecodeTables {
        huffman_decode: HuffmanDecodeStruct {
            lens: UncheckedArray::default(),
            precode_lens: UncheckedArray::default(),
            precode_decode_table: UncheckedArray::default(),
            fast_temp_litlen: Vec::with_capacity(FAST_TABLESIZE),
        },
        litlen_decode_table: UncheckedArray::default(),
        offset_decode_table: UncheckedArray::default(),
        fast_decode_table: UncheckedArray::default(),

        litlen_decode_subtable: UncheckedArray::default(),
        offset_decode_subtable: UncheckedArray::default(),

        sorted_syms: UncheckedArray::default(),
        static_codes_loaded: false,
    }
}

/// Decoder of a stream of concatenated gzip members, shared by the pull and push front ends.
struct GzipStreamDecompressor<'a> {
    input_stream: DeflateChunkedBufferInput<'a>,
    output_stream: DeflateChunkedBufferOutput<'a>,
    decode_tables: LibdeflateDecodeTables,
    gzip_decompressor: LibdeflateGzipDecompressor,
    finished: bool,
}

impl<'a> GzipStreamDecompressor<'a> {
    fn new(input_stream: DeflateChunkedBufferInput<'a>, buf_size: usize) -> Self {
        Self {
            input_stream,
            // The deflate loop only decodes while MAX_WRITE bytes are writable, so a
            // smaller output buffer would never make progress.
            output_stream: DeflateChunkedBufferOutput::new(buf_size.max(MAX_WRITE)),
            decode_tables: libdeflate_alloc_decode_tables(),
            gzip_decompressor: LibdeflateGzipDecompressor::new(),
            finished: false,
        }
    }

    fn decompress(&mut self) -> Result<LibdeflateDecompressResult, LibdeflateError> {
        if self.finished {
            if !self.output_stream.pending_output().is_empty() {
                return Ok(LibdeflateDecompressResult::MoreData);
            } else {
                return Ok(LibdeflateDecompressResult::EndOfStream);
            }
        }

        if !self.output_stream.has_writable_length(MAX_WRITE) {
            return Ok(LibdeflateDecompressResult::MoreData);
        }

        loop {
            match self.gzip_decompressor.decompress(
                &mut self.decode_tables,
                &mut self.input_stream,
                &mut self.output_stream,
            )? {
                LibdeflateDecompressResult::EndOfStream => {
                    if !self.output_stream.pending_output().is_empty() {
                        return Ok(LibdeflateDecompressResult::MoreData);
                    }

                    // Another member follows if there is any input left
                    if !self.input_stream.ensure_available(1) {
                        if !self.input_stream.is_eof() {
                            return Ok(LibdeflateDecompressResult::NeedInput);
                        }
                        self.finished = true;
                        return Ok(LibdeflateDecompressResult::EndOfStream);
                    }

                    self.gzip_decompressor = LibdeflateGzipDecompressor::new();
                }
                result => return Ok(result),
            }
        }
    }
}

pub struct LibdeflateGzipFileDecompressor {
    inner: GzipStreamDecompressor<'static>,
}

impl LibdeflateGzipFileDecompressor {
    pub fn new(file: impl AsRef<Path>, buf_size: usize) -> Self {
        Self::try_new(file, buf_size).unwrap()
    }

    pub fn try_new(file: impl AsRef<Path>, buf_size: usize) -> io::Result<Self> {
        let mut read_file = File::open(file)?;
        let input_stream = DeflateChunkedBufferInput::new(
            move |buf| loop {
                match read_file.read(buf) {
                    Ok(count) => return count,
                    Err(error) if error.kind() == io::ErrorKind::Interrupted => continue,
                    Err(_) => return 0,
                }
            },
            buf_size,
        );

        Ok(Self {
            inner: GzipStreamDecompressor::new(input_stream, buf_size),
        })
    }

    pub fn decompress(&mut self) -> Result<LibdeflateDecompressResult, LibdeflateError> {
        self.inner.decompress()
    }

    pub fn pending_output(&self) -> &[u8] {
        self.inner.output_stream.pending_output()
    }

    pub fn consume_output(&mut self, consumed_bytes: usize) {
        self.inner.output_stream.consume_output(consumed_bytes);
    }

    pub fn increase_buffer_size(&mut self, additional: usize) {
        self.inner.output_stream.increase_buffer_size(additional);
    }
}

/// Gzip decompressor fed by the caller: compressed data is pushed as it becomes available,
/// and `finish_input` marks its end.
///
/// `decompress` returns `MoreData` when the output buffer must be consumed, `NeedInput` when
/// the pushed data is used up, and `EndOfStream` once the input is finished and fully decoded.
/// `push` and `finish` wrap this loop for callers that only need an output callback.
pub struct LibdeflateGzipPushDecompressor {
    inner: GzipStreamDecompressor<'static>,
}

impl LibdeflateGzipPushDecompressor {
    pub fn new(buf_size: usize) -> Self {
        Self {
            inner: GzipStreamDecompressor::new(
                DeflateChunkedBufferInput::new_push(buf_size),
                buf_size,
            ),
        }
    }

    /// Copies as much of `data` as fits into the input buffer, returning the bytes taken.
    pub fn push_input(&mut self, data: &[u8]) -> usize {
        self.inner.input_stream.push_input(data)
    }

    /// The free part of the input buffer, to be written and then committed with `commit_input`.
    pub fn input_space_mut(&mut self) -> &mut [u8] {
        self.inner.input_stream.input_space_mut()
    }

    pub fn commit_input(&mut self, len: usize) {
        self.inner.input_stream.commit_input(len);
    }

    /// Marks the end of the compressed stream.
    pub fn finish_input(&mut self) {
        self.inner.input_stream.finish_input();
    }

    pub fn decompress(&mut self) -> Result<LibdeflateDecompressResult, LibdeflateError> {
        self.inner.decompress()
    }

    pub fn pending_output(&self) -> &[u8] {
        self.inner.output_stream.pending_output()
    }

    pub fn consume_output(&mut self, consumed_bytes: usize) {
        self.inner.output_stream.consume_output(consumed_bytes);
    }

    pub fn increase_buffer_size(&mut self, additional: usize) {
        self.inner.output_stream.increase_buffer_size(additional);
    }

    /// Decompresses all of `data`, passing full output buffers to `func`. Output that does not
    /// fill a buffer stays pending until a later call or `finish`.
    pub fn push(
        &mut self,
        mut data: &[u8],
        mut func: impl FnMut(&[u8]) -> Result<(), ()>,
    ) -> Result<(), LibdeflateError> {
        loop {
            let accepted = self.push_input(data);
            data = &data[accepted..];

            match self.decompress()? {
                LibdeflateDecompressResult::MoreData => self.flush_output(&mut func)?,
                LibdeflateDecompressResult::NeedInput => {
                    if data.is_empty() {
                        return Ok(());
                    }
                }
                LibdeflateDecompressResult::EndOfStream => return Ok(()),
            }
        }
    }

    /// Marks the end of the input and passes all the remaining output to `func`.
    pub fn finish(
        &mut self,
        mut func: impl FnMut(&[u8]) -> Result<(), ()>,
    ) -> Result<(), LibdeflateError> {
        self.finish_input();
        loop {
            match self.decompress()? {
                LibdeflateDecompressResult::MoreData => self.flush_output(&mut func)?,
                LibdeflateDecompressResult::NeedInput => {
                    unreachable!("the input is finished")
                }
                LibdeflateDecompressResult::EndOfStream => return Ok(()),
            }
        }
    }

    fn flush_output(
        &mut self,
        func: &mut impl FnMut(&[u8]) -> Result<(), ()>,
    ) -> Result<(), LibdeflateError> {
        func(self.pending_output()).map_err(|_| LibdeflateError::InsufficientSpace)?;
        self.consume_output(self.pending_output().len());
        Ok(())
    }
}

pub fn decompress_file_buffered_callback(
    file: impl AsRef<Path>,
    mut func: impl FnMut(&[u8]) -> Result<(), ()>,
    buf_size: usize,
) -> Result<(), LibdeflateError> {
    let mut decompressor = LibdeflateGzipFileDecompressor::new(file, buf_size);

    loop {
        match decompressor.decompress()? {
            LibdeflateDecompressResult::MoreData => {
                func(decompressor.pending_output())
                    .map_err(|_| LibdeflateError::InsufficientSpace)?;
                decompressor.consume_output(decompressor.pending_output().len());
            }
            LibdeflateDecompressResult::NeedInput => unreachable!("pull inputs never run dry"),
            LibdeflateDecompressResult::EndOfStream => return Ok(()),
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::decompress_deflate::{LibdeflateDeflateDecompressor, MAX_WRITE};
    use crate::decompress_gzip::LibdeflateGzipDecompressor;
    use crate::streams::deflate_chunked_buffer_input::DeflateChunkedBufferInput;
    use crate::streams::deflate_chunked_buffer_output::DeflateChunkedBufferOutput;
    use crate::{
        decompress_file_buffered_callback, libdeflate_alloc_decode_tables, DeflateInput,
        DeflateOutput, GzipStreamDecompressor, LibdeflateDecompressResult, LibdeflateError,
        LibdeflateGzipPushDecompressor,
    };
    use crc32fast::Hasher;
    use flate2::write::{DeflateEncoder, GzEncoder};
    use flate2::Compression;
    use rayon::prelude::*;
    use std::io::Write;
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::sync::Arc;
    use std::time::Instant;

    fn stored_deflate_blocks(data: &[u8], block_size: usize) -> Vec<u8> {
        let mut deflate = Vec::new();
        let chunks_len = data.chunks(block_size).count().max(1);

        for (index, chunk) in data.chunks(block_size).enumerate() {
            deflate.push(if index + 1 == chunks_len { 1 } else { 0 });
            let len = chunk.len() as u16;
            deflate.extend_from_slice(&len.to_le_bytes());
            deflate.extend_from_slice(&(!len).to_le_bytes());
            deflate.extend_from_slice(chunk);
        }

        if data.is_empty() {
            deflate.push(1);
            deflate.extend_from_slice(&0u16.to_le_bytes());
            deflate.extend_from_slice(&(!0u16).to_le_bytes());
        }

        deflate
    }

    fn gzip_stored(data: &[u8], block_size: usize) -> Vec<u8> {
        let mut gzip = vec![0x1f, 0x8b, 0x08, 0, 0, 0, 0, 0, 0, 0xff];
        gzip.extend_from_slice(&stored_deflate_blocks(data, block_size));

        let mut hasher = Hasher::new();
        hasher.update(data);
        gzip.extend_from_slice(&hasher.finalize().to_le_bytes());
        gzip.extend_from_slice(&(data.len() as u32).to_le_bytes());
        gzip
    }

    fn input_from_bytes<'a>(data: &'a [u8], buf_size: usize) -> DeflateChunkedBufferInput<'a> {
        let mut position = 0;
        DeflateChunkedBufferInput::new(
            move |buf| {
                let count = (data.len() - position).min(buf.len());
                buf[..count].copy_from_slice(&data[position..position + count]);
                position += count;
                count
            },
            buf_size,
        )
    }

    fn consume_output(output: &mut DeflateChunkedBufferOutput<'_>, decoded: &mut Vec<u8>) {
        decoded.extend_from_slice(output.pending_output());
        let pending = output.pending_output().len();
        output.consume_output(pending);
    }

    /// Pseudo-random DNA lines with repeats, so the compressor emits dynamic Huffman blocks
    /// with matches.
    fn sample_data(len: usize, seed: u64) -> Vec<u8> {
        let mut state = seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) | 1;
        let mut data = Vec::with_capacity(len + 32);
        while data.len() < len {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            if state % 8 == 0 && data.len() > 64 {
                let start = (state >> 8) as usize % (data.len() - 32);
                let count = 4 + (state >> 40) as usize % 28;
                for i in 0..count {
                    data.push(data[start + i]);
                }
            } else if state % 81 == 1 {
                data.push(b'\n');
            } else {
                data.push(b"ACGT"[(state >> 32) as usize % 4]);
            }
        }
        data.truncate(len);
        data
    }

    fn gzip_compress(data: &[u8]) -> Vec<u8> {
        let mut encoder = GzEncoder::new(Vec::new(), Compression::default());
        encoder.write_all(data).unwrap();
        encoder.finish().unwrap()
    }

    fn deflate_compress(data: &[u8]) -> Vec<u8> {
        let mut encoder = DeflateEncoder::new(Vec::new(), Compression::default());
        encoder.write_all(data).unwrap();
        encoder.finish().unwrap()
    }

    /// A pull input whose source returns at most `max_read` bytes per call, like a pipe.
    fn short_read_input<'a>(data: &'a [u8], max_read: usize) -> DeflateChunkedBufferInput<'a> {
        let mut position = 0;
        let mut calls = 0;
        DeflateChunkedBufferInput::new(
            move |buf| {
                calls += 1;
                let count = (data.len() - position)
                    .min(buf.len())
                    .min(1 + calls % max_read);
                buf[..count].copy_from_slice(&data[position..position + count]);
                position += count;
                count
            },
            1024,
        )
    }

    /// Runs a pull-mode decode step until the end of the stream, collecting the output.
    fn drain_until_end(
        output: &mut DeflateChunkedBufferOutput<'static>,
        mut step: impl FnMut(
            &mut DeflateChunkedBufferOutput<'static>,
        ) -> Result<LibdeflateDecompressResult, LibdeflateError>,
    ) -> Result<Vec<u8>, LibdeflateError> {
        let mut decoded = Vec::new();
        loop {
            match step(output)? {
                LibdeflateDecompressResult::MoreData => consume_output(output, &mut decoded),
                LibdeflateDecompressResult::NeedInput => panic!("pull input ran dry"),
                LibdeflateDecompressResult::EndOfStream => return Ok(decoded),
            }
        }
    }

    #[test]
    fn pull_input_tolerates_short_reads() {
        let data = sample_data(200_000, 1);
        let gzip = gzip_compress(&data);
        let mut input = short_read_input(&gzip, 3);
        let mut output = DeflateChunkedBufferOutput::new(MAX_WRITE * 2);
        let mut tables = libdeflate_alloc_decode_tables();
        let mut decompressor = LibdeflateGzipDecompressor::new();

        let decoded = drain_until_end(&mut output, |output| {
            decompressor.decompress(&mut tables, &mut input, output)
        })
        .unwrap();
        assert_eq!(decoded, data);
    }

    #[test]
    fn raw_deflate_tail_is_fully_decoded() {
        for len in [1, 10, 100, 1000, 10_000] {
            let data = sample_data(len, len as u64);
            let deflate = deflate_compress(&data);
            let mut input = input_from_bytes(&deflate, 4096);
            let mut output = DeflateChunkedBufferOutput::new(MAX_WRITE * 2);
            let mut tables = libdeflate_alloc_decode_tables();
            let mut decompressor = LibdeflateDeflateDecompressor::new();

            let decoded = drain_until_end(&mut output, |output| {
                decompressor.decompress(&mut tables, &mut input, output)
            })
            .unwrap();
            assert_eq!(decoded, data, "len {len}");
            assert_eq!(input.tell_stream_pos(), deflate.len(), "len {len}");
        }
    }

    /// Chunk sizes around the overread window (16) and the block header lookahead (307).
    const CHUNK_SIZES: [usize; 9] = [1, 7, 15, 16, 17, 306, 307, 308, 4096];

    fn random_sizes(count: usize, max: usize, seed: u64) -> Vec<usize> {
        let mut state = seed | 1;
        (0..count)
            .map(|_| {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                1 + state as usize % max
            })
            .collect()
    }

    fn chunk_patterns() -> Vec<Vec<usize>> {
        let mut patterns: Vec<_> = CHUNK_SIZES.iter().map(|&size| vec![size]).collect();
        patterns.push(random_sizes(64, 700, 3));
        patterns
    }

    /// Splits `data` into chunks whose sizes cycle through `sizes`.
    fn chunks_of<'a>(data: &'a [u8], sizes: &'a [usize]) -> impl Iterator<Item = &'a [u8]> + 'a {
        let mut rest = data;
        sizes.iter().cycle().map_while(move |&size| {
            if rest.is_empty() {
                return None;
            }
            let (chunk, tail) = rest.split_at(size.min(rest.len()));
            rest = tail;
            Some(chunk)
        })
    }

    /// A gzip member with every optional header field set, the extra field longer than some
    /// of the chunk sizes.
    fn gzip_with_header_fields(data: &[u8]) -> Vec<u8> {
        let flags = 0x02 | 0x04 | 0x08 | 0x10;
        let mut gzip = vec![0x1f, 0x8b, 0x08, flags, 0, 0, 0, 0, 0, 0xff];
        let extra = [7u8; 300];
        gzip.extend_from_slice(&(extra.len() as u16).to_le_bytes());
        gzip.extend_from_slice(&extra);
        gzip.extend_from_slice(b"reads.fa\0");
        gzip.extend_from_slice(b"a comment long enough to span a few chunks\0");
        gzip.extend_from_slice(&[0x12, 0x34]);
        gzip.extend_from_slice(&deflate_compress(data));

        let mut hasher = Hasher::new();
        hasher.update(data);
        gzip.extend_from_slice(&hasher.finalize().to_le_bytes());
        gzip.extend_from_slice(&(data.len() as u32).to_le_bytes());
        gzip
    }

    /// Decodes with the callback helpers, pushing `gzip` in chunks.
    fn push_decode(gzip: &[u8], sizes: &[usize]) -> Result<Vec<u8>, LibdeflateError> {
        let mut decompressor = LibdeflateGzipPushDecompressor::new(1024);
        let mut decoded = Vec::new();
        for chunk in chunks_of(gzip, sizes) {
            decompressor.push(chunk, |data| {
                decoded.extend_from_slice(data);
                Ok(())
            })?;
        }
        decompressor.finish(|data| {
            decoded.extend_from_slice(data);
            Ok(())
        })?;
        Ok(decoded)
    }

    /// Decodes with the low level loop, writing input through `input_space_mut` and consuming
    /// the output on `NeedInput` too.
    fn push_decode_eager(gzip: &[u8], sizes: &[usize]) -> Result<Vec<u8>, LibdeflateError> {
        let mut decompressor = LibdeflateGzipPushDecompressor::new(1024);
        let mut decoded = Vec::new();
        let mut chunks = chunks_of(gzip, sizes);
        let mut pending: &[u8] = &[];

        loop {
            let space = decompressor.input_space_mut();
            let count = space.len().min(pending.len());
            space[..count].copy_from_slice(&pending[..count]);
            decompressor.commit_input(count);
            pending = &pending[count..];

            let result = decompressor.decompress()?;
            decoded.extend_from_slice(decompressor.pending_output());
            decompressor.consume_output(decompressor.pending_output().len());

            match result {
                LibdeflateDecompressResult::MoreData => {}
                LibdeflateDecompressResult::NeedInput => {
                    if pending.is_empty() {
                        match chunks.next() {
                            Some(chunk) => pending = chunk,
                            None => decompressor.finish_input(),
                        }
                    }
                }
                LibdeflateDecompressResult::EndOfStream => return Ok(decoded),
            }
        }
    }

    /// Decodes a stream of gzip members from a pull input.
    fn pull_decode(input: DeflateChunkedBufferInput<'_>) -> Result<Vec<u8>, LibdeflateError> {
        let mut decompressor = GzipStreamDecompressor::new(input, 1024);
        let mut decoded = Vec::new();
        loop {
            match decompressor.decompress()? {
                LibdeflateDecompressResult::MoreData => {
                    consume_output(&mut decompressor.output_stream, &mut decoded)
                }
                LibdeflateDecompressResult::NeedInput => panic!("pull input ran dry"),
                LibdeflateDecompressResult::EndOfStream => return Ok(decoded),
            }
        }
    }

    /// BTYPE of the first deflate block of a gzip member without optional header fields.
    fn first_block_type(gzip: &[u8]) -> u8 {
        (gzip[10] >> 1) & 3
    }

    #[test]
    fn push_matches_input_for_every_chunking() {
        let dynamic = sample_data(300_000, 2);
        let fixed = b"static huffman static huffman".to_vec();
        let stored = sample_data(5_000, 4);
        let payloads = [
            ("dynamic", gzip_compress(&dynamic), dynamic),
            ("static", gzip_compress(&fixed), fixed),
            ("empty", gzip_compress(&[]), vec![]),
            ("stored", gzip_stored(&stored, 1000), stored),
        ];
        assert_eq!(first_block_type(&payloads[0].1), 2);
        assert_eq!(first_block_type(&payloads[1].1), 1);

        for (name, gzip, data) in &payloads {
            for sizes in &chunk_patterns() {
                assert_eq!(push_decode(gzip, sizes).unwrap(), *data, "{name} {sizes:?}");
                assert_eq!(
                    push_decode_eager(gzip, sizes).unwrap(),
                    *data,
                    "{name} {sizes:?}"
                );
            }
            assert_eq!(
                pull_decode(short_read_input(gzip, 3)).unwrap(),
                *data,
                "{name}"
            );
        }
    }

    #[test]
    fn push_reads_concatenated_members_with_header_fields() {
        let first = sample_data(40_000, 5);
        let second = sample_data(20_000, 6);
        let third = b"stored member".to_vec();
        let mut gzip = gzip_compress(&first);
        gzip.extend_from_slice(&gzip_with_header_fields(&second));
        gzip.extend_from_slice(&gzip_stored(&third, 1024));
        gzip.extend_from_slice(&gzip_compress(&[]));
        let expected = [first, second, third].concat();

        for sizes in &chunk_patterns() {
            assert_eq!(push_decode(&gzip, sizes).unwrap(), expected, "{sizes:?}");
            assert_eq!(
                push_decode_eager(&gzip, sizes).unwrap(),
                expected,
                "{sizes:?}"
            );
        }
        assert_eq!(
            pull_decode(input_from_bytes(&gzip, 1024)).unwrap(),
            expected
        );
        assert_eq!(pull_decode(short_read_input(&gzip, 3)).unwrap(), expected);
    }

    #[test]
    fn push_raw_deflate_reports_consumed_input() {
        let data = sample_data(50_000, 7);
        let mut stream = deflate_compress(&data);
        let deflate_len = stream.len();
        stream.extend_from_slice(b"trailing bytes after the deflate stream");

        for &size in &CHUNK_SIZES {
            let mut input = DeflateChunkedBufferInput::new_push(1024);
            let mut output = DeflateChunkedBufferOutput::new(MAX_WRITE * 2);
            let mut tables = libdeflate_alloc_decode_tables();
            let mut decompressor = LibdeflateDeflateDecompressor::new();
            let mut chunks = stream.chunks(size);
            let mut pending: &[u8] = &[];
            let mut decoded = Vec::new();

            loop {
                pending = &pending[input.push_input(pending)..];
                match decompressor
                    .decompress(&mut tables, &mut input, &mut output)
                    .unwrap()
                {
                    LibdeflateDecompressResult::MoreData => {
                        consume_output(&mut output, &mut decoded)
                    }
                    LibdeflateDecompressResult::NeedInput => {
                        if pending.is_empty() {
                            match chunks.next() {
                                Some(chunk) => pending = chunk,
                                None => input.finish_input(),
                            }
                        }
                    }
                    LibdeflateDecompressResult::EndOfStream => break,
                }
            }

            assert_eq!(decoded, data, "size {size}");
            assert_eq!(input.tell_stream_pos(), deflate_len, "size {size}");
        }
    }

    /// LSB-first bit writer for hand-built deflate streams.
    #[derive(Default)]
    struct BitWriter {
        bytes: Vec<u8>,
        bitbuf: u64,
        bitcount: u32,
    }

    impl BitWriter {
        fn bits(&mut self, value: u32, count: u32) {
            self.bitbuf |= (value as u64) << self.bitcount;
            self.bitcount += count;
            while self.bitcount >= 8 {
                self.bytes.push(self.bitbuf as u8);
                self.bitbuf >>= 8;
                self.bitcount -= 8;
            }
        }

        /// Huffman codewords are stored starting from their most significant bit.
        fn code(&mut self, (code, len): (u32, u32)) {
            self.bits(code.reverse_bits() >> (32 - len), len);
        }

        fn finish(mut self) -> Vec<u8> {
            if self.bitcount > 0 {
                self.bytes.push(self.bitbuf as u8);
            }
            self.bytes
        }
    }

    /// Canonical Huffman codewords (RFC 1951, 3.2.2) for the given codeword lengths.
    fn canonical_codes(lens: &[u32]) -> Vec<(u32, u32)> {
        let mut codes = vec![(0, 0); lens.len()];
        let mut code = 0;
        for len in 1..=15 {
            for (sym, &sym_len) in lens.iter().enumerate() {
                if sym_len == len {
                    codes[sym] = (code, len);
                    code += 1;
                }
            }
            code <<= 1;
        }
        codes
    }

    /// Writes 'a', then a match of length 3 with `offset_sym` and its extra bits set to zero,
    /// then the end of block: with offset symbol 0 it decodes to "aaaa".
    fn write_match_with_offset_symbol(
        writer: &mut BitWriter,
        litlen: &[(u32, u32)],
        offset: &[(u32, u32)],
        offset_sym: usize,
    ) {
        writer.code(litlen[b'a' as usize]);
        writer.code(litlen[257]);
        writer.code(offset[offset_sym]);
        writer.bits(0, offset_sym.saturating_sub(2) as u32 / 2);
        writer.code(litlen[256]);
    }

    fn static_block_with_offset_symbol(offset_sym: usize) -> Vec<u8> {
        let litlen_lens = [[8; 144].as_slice(), &[9; 112], &[7; 24], &[8; 8]].concat();
        let mut writer = BitWriter::default();
        writer.bits(1, 1);
        writer.bits(1, 2);
        write_match_with_offset_symbol(
            &mut writer,
            &canonical_codes(&litlen_lens),
            &canonical_codes(&[5; 32]),
            offset_sym,
        );
        writer.finish()
    }

    /// A dynamic block with codes short enough for the length and offset of the match to be
    /// merged in a single fast table entry.
    fn dynamic_block_with_offset_symbol(offset_sym: usize) -> Vec<u8> {
        const PRECODE_PERMUTATION: [usize; 19] = [
            16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15,
        ];

        let mut litlen_lens = vec![0; 258];
        litlen_lens[b'a' as usize] = 1;
        litlen_lens[256] = 2;
        litlen_lens[257] = 2;
        // A complete offset code with symbol 0 and the tested one (1 for the control case)
        let mut offset_lens = vec![0; offset_sym.max(1) + 1];
        offset_lens[0] = 1;
        offset_lens[offset_sym.max(1)] = 1;
        // The precode only needs lengths 0, 1 and 2; symbol 1 is the 18th in permutation order
        let mut precode_lens = [0; 19];
        precode_lens[0] = 1;
        precode_lens[1] = 2;
        precode_lens[2] = 2;
        let num_precode_lens = 18;
        let precode = canonical_codes(&precode_lens);

        let mut writer = BitWriter::default();
        writer.bits(1, 1);
        writer.bits(2, 2);
        writer.bits(litlen_lens.len() as u32 - 257, 5);
        writer.bits(offset_lens.len() as u32 - 1, 5);
        writer.bits(num_precode_lens as u32 - 4, 4);
        for &sym in &PRECODE_PERMUTATION[..num_precode_lens] {
            writer.bits(precode_lens[sym], 3);
        }
        for &len in litlen_lens.iter().chain(&offset_lens) {
            writer.code(precode[len as usize]);
        }
        write_match_with_offset_symbol(
            &mut writer,
            &canonical_codes(&litlen_lens),
            &canonical_codes(&offset_lens),
            offset_sym,
        );
        writer.finish()
    }

    fn decode_raw_deflate(deflate: &[u8]) -> Result<Vec<u8>, LibdeflateError> {
        let mut input = input_from_bytes(deflate, 4096);
        let mut output = DeflateChunkedBufferOutput::new(MAX_WRITE * 2);
        let mut tables = libdeflate_alloc_decode_tables();
        let mut decompressor = LibdeflateDeflateDecompressor::new();
        drain_until_end(&mut output, |output| {
            decompressor.decompress(&mut tables, &mut input, output)
        })
    }

    #[test]
    fn reserved_offset_symbols_are_bad_data() {
        for (kind, build) in [
            (
                "static",
                static_block_with_offset_symbol as fn(usize) -> Vec<u8>,
            ),
            ("dynamic", dynamic_block_with_offset_symbol),
        ] {
            assert_eq!(decode_raw_deflate(&build(0)).unwrap(), b"aaaa", "{kind}");
            for offset_sym in [30, 31] {
                assert!(
                    matches!(
                        decode_raw_deflate(&build(offset_sym)),
                        Err(LibdeflateError::BadData)
                    ),
                    "{kind} offset symbol {offset_sym}"
                );
            }
        }
    }

    #[test]
    fn truncated_streams_are_bad_data() {
        let data = sample_data(100_000, 11);
        let gzip = gzip_with_header_fields(&data);
        let empty = gzip_compress(&[]);
        let mut truncated: Vec<&[u8]> = [0, 5, 12, 200, 360, 370, gzip.len() / 2]
            .iter()
            .chain(&[
                gzip.len() - 9,
                gzip.len() - 8,
                gzip.len() - 3,
                gzip.len() - 1,
            ])
            .map(|&cut| &gzip[..cut])
            .collect();
        // Before the trailer checks, a zero filled trailer passed for an empty member
        truncated.push(&empty[..empty.len() - 8]);
        truncated.push(&empty[..empty.len() - 4]);

        for stream in truncated {
            let len = stream.len();
            for size in [1, 307, 4096] {
                assert!(
                    matches!(push_decode(stream, &[size]), Err(LibdeflateError::BadData)),
                    "len {len} size {size}"
                );
            }
            assert!(
                matches!(
                    pull_decode(input_from_bytes(stream, 1024)),
                    Err(LibdeflateError::BadData)
                ),
                "len {len}"
            );
        }
    }

    /// A stream cut anywhere fails without writing a byte that is not data: an instruction
    /// that runs past the end of the input, into the zero padding after it, is rejected before
    /// its bytes are written.
    #[test]
    fn truncated_streams_write_only_their_data() {
        let data = sample_data(5_000, 13);
        let deflate = deflate_compress(&data);
        for cut in 1..deflate.len() {
            for buf_size in [1024, 4096] {
                let mut input = input_from_bytes(&deflate[..cut], buf_size);
                let mut output = DeflateChunkedBufferOutput::new(MAX_WRITE * 2);
                let mut tables = libdeflate_alloc_decode_tables();
                let mut decompressor = LibdeflateDeflateDecompressor::new();
                let mut decoded = Vec::new();
                let result = loop {
                    match decompressor.decompress(&mut tables, &mut input, &mut output) {
                        Ok(LibdeflateDecompressResult::MoreData) => {
                            consume_output(&mut output, &mut decoded)
                        }
                        result => break result,
                    }
                };
                consume_output(&mut output, &mut decoded);
                assert!(
                    matches!(result, Err(LibdeflateError::BadData)),
                    "cut {cut}, buffer {buf_size}"
                );
                assert!(
                    data.starts_with(&decoded),
                    "cut {cut}, buffer {buf_size}: {} bytes written, not all of them data",
                    decoded.len()
                );
            }
        }
    }

    #[test]
    fn gzip_decompress_returns_more_data_when_output_is_full() {
        let data: Vec<u8> = (0..4096).map(|i| (i % 251) as u8).collect();
        let gzip = gzip_stored(&data, 1024);
        let mut input = input_from_bytes(&gzip, 1024);
        let mut output = DeflateChunkedBufferOutput::new(300);
        let mut tables = libdeflate_alloc_decode_tables();
        let mut decompressor = LibdeflateGzipDecompressor::new();
        let mut decoded = Vec::new();
        let mut more_data_count = 0;

        loop {
            match decompressor
                .decompress(&mut tables, &mut input, &mut output)
                .unwrap()
            {
                LibdeflateDecompressResult::MoreData => {
                    assert!(!output.pending_output().is_empty());
                    more_data_count += 1;
                    consume_output(&mut output, &mut decoded);
                }
                LibdeflateDecompressResult::NeedInput => panic!("pull input ran dry"),
                LibdeflateDecompressResult::EndOfStream => break,
            }
        }

        assert!(more_data_count > 1);
        assert_eq!(decoded, data);
    }

    #[test]
    fn deflate_resumes_inside_uncompressed_blocks() {
        let data: Vec<u8> = (0..1500).map(|i| (255 - (i % 251)) as u8).collect();
        let deflate = stored_deflate_blocks(&data, 1500);
        let mut input = input_from_bytes(&deflate, 4096);
        let mut output = DeflateChunkedBufferOutput::new(300);
        let mut tables = libdeflate_alloc_decode_tables();
        let mut decompressor = LibdeflateDeflateDecompressor::new();
        let mut decoded = Vec::new();
        let mut more_data_count = 0;

        loop {
            match decompressor
                .decompress(&mut tables, &mut input, &mut output)
                .unwrap()
            {
                LibdeflateDecompressResult::MoreData => {
                    assert!(!output.pending_output().is_empty());
                    more_data_count += 1;
                    consume_output(&mut output, &mut decoded);
                }
                LibdeflateDecompressResult::NeedInput => panic!("pull input ran dry"),
                LibdeflateDecompressResult::EndOfStream => break,
            }
        }

        assert!(more_data_count > 1);
        assert_eq!(decoded, data);
    }

    #[test]
    fn gzip_bad_crc_is_reported_after_pending_output_is_consumed() {
        let data = b"crc validation waits for final output";
        let mut gzip = gzip_stored(data, 1024);
        let crc_start = gzip.len() - 8;
        gzip[crc_start] ^= 0x80;

        let mut input = input_from_bytes(&gzip, 1024);
        let mut output = DeflateChunkedBufferOutput::new(300);
        let mut tables = libdeflate_alloc_decode_tables();
        let mut decompressor = LibdeflateGzipDecompressor::new();
        let mut decoded = Vec::new();
        let mut saw_output = false;

        loop {
            match decompressor.decompress(&mut tables, &mut input, &mut output) {
                Ok(LibdeflateDecompressResult::MoreData) => {
                    saw_output = true;
                    consume_output(&mut output, &mut decoded);
                }
                Ok(LibdeflateDecompressResult::EndOfStream) => {
                    panic!("bad crc unexpectedly reached end of stream");
                }
                Ok(LibdeflateDecompressResult::NeedInput) => panic!("pull input ran dry"),
                Err(LibdeflateError::BadData) => break,
                Err(error) => panic!("unexpected error: {:?}", error),
            }
        }

        assert!(saw_output);
        assert_eq!(decoded, data);
    }

    #[test]
    fn decompress_file_buffered_reads_concatenated_gzip_members() {
        let first = b"first gzip member";
        let second = b"second gzip member";
        let mut gzip = gzip_stored(first, 1024);
        gzip.extend_from_slice(&gzip_stored(second, 1024));

        let path = std::env::temp_dir().join(format!(
            "streaming_libdeflate_concat_{}_{}.gz",
            std::process::id(),
            gzip.len()
        ));
        std::fs::write(&path, &gzip).unwrap();

        let mut decoded = Vec::new();
        let result = decompress_file_buffered_callback(
            &path,
            |data| {
                decoded.extend_from_slice(data);
                Ok(())
            },
            300,
        );
        let _ = std::fs::remove_file(&path);

        result.unwrap();
        assert_eq!(decoded, [first.as_slice(), second.as_slice()].concat());
    }

    /// Decompression throughput over a directory of gzip files.
    ///
    /// Needs a corpus, so it is ignored by default. Point
    /// `STREAMING_LIBDEFLATE_BENCH_DIR` at a directory of gzip files to run it.
    #[test]
    #[ignore = "benchmark: set STREAMING_LIBDEFLATE_BENCH_DIR to a directory of gzip files to run"]
    fn decompression_speed() {
        let dir = match std::env::var_os("STREAMING_LIBDEFLATE_BENCH_DIR") {
            Some(dir) => dir,
            None => {
                eprintln!(
                    "skipped: set STREAMING_LIBDEFLATE_BENCH_DIR to a directory of gzip files \
                     to run this benchmark"
                );
                return;
            }
        };

        let context = Arc::new(AtomicUsize::new(0));

        let paths = std::fs::read_dir(&dir).unwrap();
        let mut paths_vec = Vec::new();

        for path in paths {
            paths_vec.push(path.unwrap().path());
        }

        paths_vec.sort();
        paths_vec.truncate(10000);
        let start = Instant::now();

        paths_vec.into_par_iter().for_each(|file| {
            let context = context.clone();

            match decompress_file_buffered_callback(
                &file,
                |data| {
                    let mut rem = 0;
                    for d in data {
                        rem += *d as usize;
                    }
                    context.fetch_add(rem, Ordering::Relaxed);
                    Ok(())
                },
                1024 * 512,
            ) {
                Ok(_) => {}
                Err(_error) => {
                    println!("Error: {}", file.display());
                }
            }
        });

        println!("Bench duration: {:.2}", start.elapsed().as_secs_f32());
    }
}
