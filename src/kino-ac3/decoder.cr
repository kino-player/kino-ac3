module Kino::AC3
  # Streaming ATSC A/52 AC-3 & E-AC-3 (Dolby Digital / Dolby Digital Plus) decoder
  # operating directly on any Crystal `IO`.
  class Decoder
    getter sample_rate : Int32 = 0
    getter channels : Int32 = 0
    getter source_channels : Int32 = 0
    getter bitrate : Int32 = 0
    getter acmod : Int32 = 0
    getter? lfeon : Bool = false
    getter? eac3 : Bool = false
    getter strmtyp : Int32 = 0
    getter substreamid : Int32 = 0
    getter num_blocks : Int32 = 6
    getter chanmap : UInt16 = 0_u16
    getter current_frame : Int64 = 0_i64

    @io : IO
    @downmix_stereo : Bool
    @start_offset : Int64? = nil
    @frame_decoder = FrameDecoder.new

    @pending_frame : Bytes? = nil
    @pcm_buf : Slice(Float32) = Slice(Float32).empty
    @pcm_frames : Int32 = 0
    @pcm_cursor : Int32 = 0
    @eof : Bool = false

    def initialize(@io : IO, *, downmix_stereo : Bool = true)
      @downmix_stereo = downmix_stereo
      @start_offset = begin
        @io.pos.to_i64
      rescue IO::Error
        nil
      end

      frame = read_next_sync_frame!
      raise Error.new("Not a valid AC-3 stream (no 0x0B77 sync frame found)") unless frame
      info = FrameDecoder.parse_header(frame)
      @sample_rate = info.sample_rate
      @source_channels = info.source_channels
      @channels = @downmix_stereo ? 2 : info.source_channels
      @bitrate = info.bitrate
      @acmod = info.acmod
      @lfeon = info.lfeon
      @eac3 = info.eac3?
      @strmtyp = info.strmtyp
      @substreamid = info.substreamid
      @num_blocks = info.num_blocks
      @chanmap = info.chanmap
      @pending_frame = frame
    end

    # Decodes up to `buffer.size // channels` interleaved `Float32` PCM frames
    # into *buffer*. Returns the number of PCM frames read (`0` at EOF).
    def read(buffer : Slice(Float32)) : Int32
      raise ArgumentError.new("Output buffer size must be a multiple of channels (#{@channels})") unless buffer.size % @channels == 0
      requested = buffer.size // @channels
      written = 0

      while written < requested
        if @pcm_cursor >= @pcm_frames
          break unless decode_next_frame!
        end
        avail = @pcm_frames - @pcm_cursor
        take = avail < (requested - written) ? avail : (requested - written)
        n = take * @channels
        buffer[written * @channels, n].copy_from(@pcm_buf[@pcm_cursor * @channels, n])
        @pcm_cursor += take
        @current_frame += take
        written += take
      end

      written
    end

    # Seeks to zero-based PCM frame *frame* (requires a seekable `IO`).
    def seek(frame : Int64) : Nil
      raise ArgumentError.new("AC-3 seek frame must be non-negative") if frame < 0
      start = @start_offset || raise Error.new("Cannot seek non-seekable AC-3 stream")
      @io.pos = start
      @frame_decoder.reset
      @pcm_frames = 0
      @pcm_cursor = 0
      @current_frame = 0_i64
      @eof = false
      @pending_frame = read_next_sync_frame!

      while @current_frame < frame
        break unless decode_next_frame!
        if @current_frame + @pcm_frames <= frame
          @current_frame += @pcm_frames
          @pcm_cursor = @pcm_frames
        else
          @pcm_cursor = (frame - @current_frame).to_i32
          @current_frame = frame
          break
        end
      end
    end

    private def decode_next_frame! : Bool
      return false if @eof

      frame = @pending_frame
      @pending_frame = nil
      frame ||= read_next_sync_frame!

      unless frame
        @eof = true
        return false
      end

      @pcm_buf = @frame_decoder.decode_frame(frame, downmix_stereo: @downmix_stereo)
      info = @frame_decoder.last_info
      @pcm_frames = info ? (info.num_blocks * FrameDecoder::SAMPLES_PER_BLOCK) : FrameDecoder::SAMPLES_PER_FRAME
      @pcm_cursor = 0
      true
    end

    # Scans the IO for the next valid 0x0B 0x77 AC-3 or E-AC-3 frame and reads all its bytes.
    private def read_next_sync_frame! : Bytes?
      prev_is_0b = false
      header = Bytes.new(7, 0_u8)

      loop do
        b = @io.read_byte
        return nil unless b

        if prev_is_0b && b == 0x77_u8
          header[0] = 0x0B_u8
          header[1] = 0x77_u8
          # Read remaining 5 bytes of SyncInfo + start of BSI
          if read_exact(header[2, 5])
            bsid = (header[5] >> 3).to_i32
            frame_bytes = 0
            valid = false
            skip_dependent = false

            if bsid <= 10
              fscod = (header[4] >> 6).to_i32
              frmsizecod = (header[4] & 0x3F_u8).to_i32
              if fscod < 3 && frmsizecod < 38
                frame_bytes = Tables::FRAME_SIZE_WORDS[frmsizecod][fscod] * 2
                valid = true
              end
            elsif bsid <= 16
              strmtyp = (header[2] >> 6).to_i32
              frmsiz = (((header[2] & 0x07_u8).to_i32 << 8) | header[3].to_i32)
              fscod = (header[4] >> 6).to_i32
              fscod2 = ((header[4] >> 4) & 0x03_u8).to_i32
              if strmtyp < 3 && !(fscod == 3 && fscod2 == 3)
                frame_bytes = (frmsiz + 1) * 2
                if frame_bytes >= 7
                  valid = true
                  skip_dependent = (strmtyp == 1)
                end
              end
            end

            if valid
              frame = Bytes.new(frame_bytes, 0_u8)
              frame[0, 7].copy_from(header)
              if read_exact(frame[7, frame_bytes - 7])
                return frame unless skip_dependent
                prev_is_0b = false
                next
              else
                return nil
              end
            end
          else
            return nil
          end
          prev_is_0b = false
        else
          prev_is_0b = (b == 0x0B_u8)
        end
      end
    end

    private def read_exact(buf : Bytes) : Bool
      total = 0
      while total < buf.size
        n = @io.read(buf[total, buf.size - total])
        return false if n == 0
        total += n
      end
      true
    end
  end
end
