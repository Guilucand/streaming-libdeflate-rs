use crate::decompress_deflate::MAX_BLOCK_HEADER_LOOKAHEAD;
use crate::DeflateInput;
use std::cmp::min;
use std::mem::size_of;

/// Smallest accepted buffer size: a whole block header must fit next to the look-back bytes,
/// otherwise the decoder would wait forever for input that cannot be buffered.
pub const MIN_INPUT_BUFFER_SIZE: usize = 1024;

/// Zeroed bytes after the end of the data, read by the decoder once the input is finished.
/// A block header parsed at EOF can read up to a word past the end plus its whole lookahead.
const INPUT_PAD: usize = MAX_BLOCK_HEADER_LOOKAHEAD + 2 * size_of::<usize>();

/// At EOF the bit buffer can still hold real bits while the position is up to a word past the
/// end, so decoding continues on the zero padding until then.
const EOF_POSITION_SLACK: usize = size_of::<usize>();

const_assert!(MIN_INPUT_BUFFER_SIZE >= MAX_BLOCK_HEADER_LOOKAHEAD + 2 * size_of::<usize>());

/// Input buffer fed either by a read function (pull) or by `push_input` (push).
///
/// Without a read function the input can run dry before its end, and the decoders then return
/// `NeedInput` until more data is pushed or `finish_input` marks the end of the stream.
pub struct DeflateChunkedBufferInput<'a> {
    buffer: Box<[u8]>,
    buf_size: usize,
    global_position_offset: usize,
    position: usize,
    end_position: usize,
    // Exclusive: the position is readable with overread while below this value
    overread_position_limit: usize,
    eof: bool,
    func: Option<Box<dyn FnMut(&mut [u8]) -> usize + 'a>>,
}

impl<'a> DeflateChunkedBufferInput<'a> {
    pub fn new<F: FnMut(&mut [u8]) -> usize + 'a>(read_func: F, buf_size: usize) -> Self {
        Self::with_source(Some(Box::new(read_func)), buf_size)
    }

    /// Creates an input that is filled with `push_input` or `input_space_mut` + `commit_input`.
    pub fn new_push(buf_size: usize) -> Self {
        Self::with_source(None, buf_size)
    }

    fn with_source(func: Option<Box<dyn FnMut(&mut [u8]) -> usize + 'a>>, buf_size: usize) -> Self {
        let buf_size = buf_size.max(MIN_INPUT_BUFFER_SIZE);
        Self {
            buffer: vec![0; buf_size + INPUT_PAD].into_boxed_slice(),
            buf_size,
            global_position_offset: 0,
            position: 0,
            end_position: 0,
            overread_position_limit: 0,
            eof: false,
            func,
        }
    }

    /// Copies as much of `data` as fits into the buffer, returning the number of bytes taken.
    pub fn push_input(&mut self, data: &[u8]) -> usize {
        let space = self.input_space_mut();
        let count = min(data.len(), space.len());
        space[..count].copy_from_slice(&data[..count]);
        self.commit_input(count);
        count
    }

    /// The free part of the buffer, to be written directly and then committed with
    /// `commit_input`. Empty once the input is finished.
    pub fn input_space_mut(&mut self) -> &mut [u8] {
        if self.eof {
            return &mut [];
        }
        self.compact();
        &mut self.buffer[self.end_position..self.buf_size]
    }

    /// Marks `len` bytes written to `input_space_mut` as valid input.
    pub fn commit_input(&mut self, len: usize) {
        assert!(!self.eof || len == 0, "input committed after finish_input");
        assert!(self.end_position + len <= self.buf_size);
        self.end_position += len;
        self.update_limit();
    }

    /// Marks the end of the stream: no more input will be pushed.
    pub fn finish_input(&mut self) {
        if !self.eof {
            self.set_eof();
        }
    }

    fn update_limit(&mut self) {
        self.overread_position_limit = if self.eof {
            self.end_position + EOF_POSITION_SLACK
        } else {
            (self.end_position + 1).saturating_sub(Self::MAX_OVERREAD)
        };
    }

    fn set_eof(&mut self) {
        self.eof = true;
        // Compaction leaves stale bytes after the end, the decoder must only see zeros there
        self.buffer[self.end_position..self.end_position + INPUT_PAD].fill(0);
        self.update_limit();
    }

    /// Moves the unread data to the front of the buffer, keeping `MAX_LOOK_BACK` bytes before
    /// the current position.
    fn compact(&mut self) {
        debug_assert!(self.position <= self.end_position);
        let keep_buf_len = min(self.position, Self::MAX_LOOK_BACK);
        let move_offset = self.position - keep_buf_len;
        if move_offset == 0 {
            return;
        }
        let move_amount = self.end_position - move_offset;

        self.global_position_offset += move_offset;
        unsafe {
            std::ptr::copy(
                self.buffer.as_ptr().add(move_offset),
                self.buffer.as_mut_ptr(),
                move_amount,
            );
        }
        self.position -= move_offset;
        self.end_position -= move_offset;
        self.update_limit();
    }

    /// Reads from the source until `required` bytes are available or the source ends. Push
    /// inputs are only filled through `push_input`, so there is nothing to do for them.
    #[cold]
    #[inline(never)]
    fn refill_buffer(&mut self, required: usize) {
        if self.eof || self.func.is_none() {
            return;
        }

        self.compact();
        while self.available() < required && self.end_position < self.buf_size {
            let read_func = self.func.as_mut().unwrap();
            let count = read_func(&mut self.buffer[self.end_position..self.buf_size]);
            if count == 0 {
                self.set_eof();
                return;
            }
            self.end_position += count;
        }
        self.update_limit();
    }
}

impl<'a> DeflateInput for DeflateChunkedBufferInput<'a> {
    #[inline(always)]
    unsafe fn get_le_word_no_advance(&mut self) -> usize {
        usize::from_le_bytes(
            *(self.buffer.as_ptr().add(self.position) as *const [u8; std::mem::size_of::<usize>()]),
        )
        .to_le()
    }

    #[inline(always)]
    fn move_stream_pos<const REFILL: bool>(&mut self, amount: isize) {
        const REFILL: bool = true;
        if REFILL && amount > 0 {
            if self.position + amount as usize > self.end_position {
                self.refill_buffer(amount as usize);
            }
        }

        self.position = self.position.wrapping_add_signed(amount);
    }

    #[inline(always)]
    fn get_stream_pos_mut(&mut self) -> &mut usize {
        &mut self.position
    }

    fn tell_stream_pos(&self) -> usize {
        self.global_position_offset + self.position
    }

    fn tell_stream_end(&self) -> usize {
        self.global_position_offset + self.end_position
    }

    #[inline(always)]
    fn read<const REFILL: bool>(&mut self, out_data: &mut [u8]) -> usize {
        const REFILL: bool = true;
        if REFILL && self.available() < out_data.len() {
            self.refill_buffer(out_data.len());
        }

        let avail_bytes = min(out_data.len(), self.available());

        unsafe {
            std::ptr::copy_nonoverlapping(
                self.buffer.as_ptr().add(self.position),
                out_data.as_mut_ptr(),
                avail_bytes,
            );
            self.position += avail_bytes;
        }
        avail_bytes
    }

    #[inline(always)]
    fn ensure_overread_length(&mut self) {
        if self.position >= self.overread_position_limit {
            self.refill_buffer(Self::MAX_OVERREAD);
        }
    }

    #[inline(always)]
    fn has_readable_overread(&self) -> bool {
        self.position < self.overread_position_limit
    }

    #[inline(always)]
    fn available(&self) -> usize {
        self.end_position.saturating_sub(self.position)
    }

    #[inline(always)]
    fn is_eof(&self) -> bool {
        self.eof
    }

    #[inline(always)]
    fn ensure_available(&mut self, n: usize) -> bool {
        if self.available() < n {
            self.refill_buffer(n);
        }
        self.available() >= n
    }
}
