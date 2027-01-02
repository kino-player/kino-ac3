module Kino::AC3
  # Pure-Crystal ATSC A/52 (AC-3 / Dolby Digital) audio encoder.
  #
  # Supports mono (1ch), stereo (2ch), and multichannel (3..6ch, up to 5.1)
  # PCM input in standard SMPTE/WAV channel order at 48 kHz, 44.1 kHz, or 32 kHz.
  # Produces spec-compliant AC-3 syncframes with exact `crc1` and `crc2` checksums,
  # 512-point KBD-windowed forward MDCT, adaptive D15/D25/D45/REUSE exponent coding,
  # shared A/52 §7.2 parametric bit allocation, and grouped mantissa packing.
  class Encoder
    SAMPLES_PER_BLOCK = FrameDecoder::SAMPLES_PER_BLOCK
    BLOCKS_PER_FRAME  = FrameDecoder::BLOCKS_PER_FRAME
    SAMPLES_PER_FRAME = FrameDecoder::SAMPLES_PER_FRAME

    EXP_REUSE = FrameDecoder::EXP_REUSE
    EXP_D15   = FrameDecoder::EXP_D15
    EXP_D25   = FrameDecoder::EXP_D25
    EXP_D45   = FrameDecoder::EXP_D45

    # Default A/52 bit allocation parameters (matching FFmpeg ac3enc / A/52 defaults)
    SDCYCOD  = 2
    FDCYCOD  = 1
    SGAINCOD = 1
    DBPBCOD  = 2
    FLOORCOD = 7
    FGAINCOD = 4

    getter sample_rate : Int32
    getter channels : Int32
    getter bitrate : Int32
    getter fscod : Int32
    getter frmsizecod : Int32
    getter frame_bytes : Int32
    getter acmod : Int32
    getter? lfeon : Bool
    getter nfchans : Int32
    getter frames_written : Int64 = 0_i64
    getter? finished : Bool = false

    @io : IO
    @mdct = IMDCT.new
    @bit_alloc = BitAllocation.new

    # SMPTE input channel index -> AC-3 bitstream channel index (0..nfchans-1, plus LFE at nfchans)
    @in_map = StaticArray(Int32, 6).new(0)

    # MDCT overlap delay buffers per AC-3 channel (previous block's 256 PCM samples)
    @delay = Array(Array(Float64)).new(6) { Array(Float64).new(256, 0.0) }
    @block_in = Array(Float64).new(256, 0.0)

    # Per-frame spectral coefficients: [block 0..5][ac3_ch 0..5][bin 0..255]
    @coeffs = Array(Array(Array(Float64))).new(6) { Array(Array(Float64)).new(6) { Array(Float64).new(256, 0.0) } }

    # Raw and encoded exponents: [block 0..5][ac3_ch 0..5][bin 0..255]
    @raw_exps = Array(Array(Array(Int32))).new(6) { Array(Array(Int32)).new(6) { Array(Int32).new(256, 24) } }
    @dec_exps = Array(Array(Array(Int32))).new(6) { Array(Array(Int32)).new(6) { Array(Int32).new(256, 24) } }
    @bap = Array(Array(Array(Int32))).new(6) { Array(Array(Int32)).new(6) { Array(Int32).new(256, 0) } }

    # Per-block, per-channel exponent strategies and packed exponent payloads
    @chexpstr = Array(Array(Int32)).new(6) { Array(Int32).new(5, ::Kino::AC3::Encoder::EXP_D15) }
    @lfeexpstr = StaticArray(Int32, 6).new(::Kino::AC3::Encoder::EXP_REUSE)
    @chbwcod = StaticArray(Int32, 5).new(48)
    @endmant = StaticArray(Int32, 5).new(217)
    @absexp = Array(Array(Int32)).new(6) { Array(Int32).new(6, 0) }
    @exp_grps = Array(Array(Array(Int32))).new(6) { Array(Array(Int32)).new(6) { Array(Int32).new(85, 0) } }
    @exp_ngrp = Array(Array(Int32)).new(6) { Array(Int32).new(6, 0) }
    @dithflag = Array(Array(Bool)).new(6) { Array(Bool).new(5, true) }

    # Scratch arrays for exponent differential encoding
    @min_exp = Array(Int32).new(256, 24)
    @grp_exp = Array(Int32).new(256, 24)

    # Scratch arrays for 2-pass grouped mantissa packing
    @q3_list = Array(Int32).new(512)
    @q5_list = Array(Int32).new(512)
    @q11_list = Array(Int32).new(512)
    @q_asym = Array(Array(Int32)).new(6) { Array(Int32).new(256, 0) }

    # Streaming PCM sample buffer (up to 1536 interleaved frames)
    @pcm_buf : Slice(Float32)
    @pcm_frames : Int32 = 0

    # Opens a block-scoped streaming AC-3 encoder writing to *io*, automatically
    # finishing (flushing any partial frame) when the block exits.
    def self.open(
      io : IO,
      *,
      sample_rate : Int32 = 48_000,
      channels : Int32 = 2,
      bitrate : Int32? = nil,
      &
    )
      encoder = new(io, sample_rate: sample_rate, channels: channels, bitrate: bitrate)
      begin
        yield encoder
      ensure
        encoder.finish unless encoder.finished?
      end
    end

    def initialize(
      @io : IO = IO::Memory.new,
      *,
      sample_rate : Int32 = 48_000,
      channels : Int32 = 2,
      bitrate : Int32? = nil,
    )
      @fscod = case sample_rate
               when 48_000 then 0
               when 44_100 then 1
               when 32_000 then 2
               else
                 raise ArgumentError.new("Unsupported AC-3 sample rate: #{sample_rate} (expected 48000, 44100, or 32000)")
               end
      @sample_rate = sample_rate

      unless (1..6).includes?(channels)
        raise ArgumentError.new("Unsupported AC-3 channel count: #{channels} (expected 1..6)")
      end
      @channels = channels

      @acmod, @lfeon = case channels
                       when 1 then {1, false} # 1/0 (C)
                       when 2 then {2, false} # 2/0 (L, R)
                       when 3 then {3, false} # 3/0 (L, C, R)
                       when 4 then {6, false} # 2/2 (L, R, Ls, Rs)
                       when 5 then {7, false} # 3/2 (L, C, R, Ls, Rs)
                       else        {7, true}  # 3/2 + LFE (5.1)
                       end
      @nfchans = Tables::NFCHANS[@acmod]

      # Map AC-3 bitstream channel index -> SMPTE/WAV interleaved input channel index
      case channels
      when 1
        @in_map[0] = 0
      when 2
        @in_map[0] = 0; @in_map[1] = 1
      when 3
        @in_map[0] = 0; @in_map[1] = 2; @in_map[2] = 1
      when 4
        @in_map[0] = 0; @in_map[1] = 1; @in_map[2] = 2; @in_map[3] = 3
      when 5
        @in_map[0] = 0; @in_map[1] = 2; @in_map[2] = 1; @in_map[3] = 3; @in_map[4] = 4
      when 6
        @in_map[0] = 0; @in_map[1] = 2; @in_map[2] = 1; @in_map[3] = 4; @in_map[4] = 5; @in_map[5] = 3
      end

      target_br = bitrate || default_bitrate(channels)
      raise ArgumentError.new("AC-3 bitrate must be positive, got #{target_br}") unless target_br > 0

      best_idx = 0
      best_diff = Int32::MAX
      Tables::BITRATES.each_with_index do |kbps, idx|
        diff = (kbps * 1000 - target_br).abs
        if diff < best_diff
          best_diff = diff
          best_idx = idx
        end
      end

      @frmsizecod = best_idx * 2
      @bitrate = Tables::BITRATES[best_idx] * 1000
      @frame_bytes = Tables::FRAME_SIZE_WORDS[@frmsizecod][@fscod] * 2
      @pcm_buf = Slice(Float32).new(SAMPLES_PER_FRAME * @channels, 0.0_f32)
    end

    # Resets MDCT overlap delay buffers and any pending buffered PCM samples.
    def reset : Nil
      @delay.each(&.fill(0.0))
      @pcm_frames = 0
      @frames_written = 0_i64
      @finished = false
    end

    # Encodes up to `SAMPLES_PER_FRAME` (1536) interleaved `Float32` PCM frames into
    # a single complete AC-3 syncframe `Bytes`. If fewer than 1536 frames are passed,
    # the remaining samples are zero-padded.
    def encode_frame(samples : Slice(Float32)) : Bytes
      raise ArgumentError.new("Interleaved sample count must be a multiple of channels (#{@channels})") unless samples.size % @channels == 0
      n_frames = samples.size // @channels
      if n_frames > SAMPLES_PER_FRAME
        raise ArgumentError.new("AC-3 frame accepts at most #{SAMPLES_PER_FRAME} PCM frames, got #{n_frames}")
      end

      # 1. Forward 512-point KBD-windowed MDCT across 6 audio blocks
      total_ch = @nfchans + (@lfeon ? 1 : 0)
      max_coeff = 1.0 - Math.ldexp(1.0, -15)

      BLOCKS_PER_FRAME.times do |blk|
        blk_start = blk * SAMPLES_PER_BLOCK
        total_ch.times do |ac3_ch|
          in_ch = @in_map[ac3_ch]
          block_peak = 0.0

          SAMPLES_PER_BLOCK.times do |i|
            frame_idx = blk_start + i
            v = if frame_idx < n_frames
                  s = samples[frame_idx * @channels + in_ch]
                  s.finite? ? s.to_f64.clamp(-1.0, 1.0) : 0.0
                else
                  0.0
                end
            av = v.abs
            block_peak = av if av > block_peak
            @block_in[i] = v
          end

          @dithflag[blk][ac3_ch] = block_peak > 1e-6 if ac3_ch < @nfchans

          c = @coeffs[blk][ac3_ch]
          @mdct.mdct_512(@block_in.to_unsafe, @delay[ac3_ch].to_unsafe, c.to_unsafe)

          # Clamp to strictly < 1.0 so exponent >= 0 is always guaranteed
          256.times do |k|
            val = c[k]
            if val > max_coeff
              c[k] = max_coeff
            elsif val < -max_coeff
              c[k] = -max_coeff
            end
          end
        end
      end

      # 2. Choose bandwidth (`chbwcod` -> `endmant`) and compute raw exponents
      base_bwcod = default_chbwcod
      @nfchans.times do |ch|
        @chbwcod[ch] = base_bwcod
        @endmant[ch] = ((base_bwcod + 12) * 3) + 37
      end

      BLOCKS_PER_FRAME.times do |blk|
        @nfchans.times do |ch|
          c = @coeffs[blk][ch]
          re = @raw_exps[blk][ch]
          em = @endmant[ch]
          k = 0
          while k < em
            re[k] = raw_exp(c[k])
            k += 1
          end
        end

        if @lfeon
          c = @coeffs[blk][@nfchans]
          re = @raw_exps[blk][@nfchans]
          7.times { |k| re[k] = raw_exp(c[k]) }
        end
      end

      # 3. Select exponent strategies and pack differential exponents within budget
      select_and_encode_exponents!

      # 4. Exact header + exponent bit accounting
      fixed_bits = compute_fixed_bits
      frame_payload_limit = @frame_bytes * 8 - 18 # reserve auxdatae (1) + crcrsv (1) + crc2 (16)
      avail_mant_bits = frame_payload_limit - fixed_bits

      # 5. Binary search on SNR offset (snr_idx in 0..1023 -> csnroffst 0..63, fsnroffst 0..15)
      best_snr = find_best_snr_offset(avail_mant_bits)
      csnroffst = best_snr >> 4
      fsnroffst = best_snr & 0xF
      compute_all_baps(csnroffst, fsnroffst)

      # 6. Serialize complete AC-3 frame bitstream + backpatch crc1 and crc2
      frame = Bytes.new(@frame_bytes, 0_u8)
      bw = BitWriter.new(frame)
      write_sync_and_bsi(bw)

      BLOCKS_PER_FRAME.times do |blk|
        write_audio_block(bw, blk, csnroffst, fsnroffst)
      end

      if bw.bit_pos > frame_payload_limit
        raise Error.new("AC-3 encoder bit budget overflow (#{bw.bit_pos} > #{frame_payload_limit})")
      end

      # Zero-pad up to auxdatae (0), crcrsv (0), crc2 (16-bit placeholder)
      bw.zero_pad_to(frame_payload_limit)
      bw.write_bit(0)      # auxdatae = 0
      bw.write_bit(0)      # crcrsv = 0
      bw.write_bits(0, 16) # crc2 placeholder

      # Backpatch CRC-16-IBM (crc1 over first 5/8 of frame, crc2 over remainder)
      frame_words = @frame_bytes >> 1
      crc1_words = (frame_words >> 1) + (frame_words >> 3)
      crc1_bytes = crc1_words * 2

      crc1 = Tables.compute_crc1(frame[4, crc1_bytes - 4])
      frame[2] = ((crc1 >> 8) & 0xFF_u16).to_u8
      frame[3] = (crc1 & 0xFF_u16).to_u8

      crc2 = Tables.crc16(frame[crc1_bytes, @frame_bytes - 2 - crc1_bytes])
      if crc2 == 0x0B77_u16
        # ATSC A/52 §7.11: invert crcrsv (LSB of byte frame_bytes - 3) to avoid syncword collision
        frame[@frame_bytes - 3] = frame[@frame_bytes - 3] ^ 0x01_u8
        crc2 = Tables.crc16(frame[crc1_bytes, @frame_bytes - 2 - crc1_bytes])
      end
      frame[@frame_bytes - 2] = ((crc2 >> 8) & 0xFF_u16).to_u8
      frame[@frame_bytes - 1] = (crc2 & 0xFF_u16).to_u8

      frame
    end

    # Streams interleaved `Float32` PCM samples into the encoder, writing complete
    # 1536-sample AC-3 frames to the output `IO` as full frames accumulate.
    def write_interleaved(samples : Slice(Float32)) : Nil
      raise Error.new("AC-3 encoder is already finished") if @finished
      raise ArgumentError.new("Interleaved sample count must be a multiple of channels (#{@channels})") unless samples.size % @channels == 0
      return if samples.empty?

      total_frames = samples.size // @channels
      cursor = 0

      while cursor < total_frames
        space = SAMPLES_PER_FRAME - @pcm_frames
        take = total_frames - cursor
        take = space if take > space

        src_off = cursor * @channels
        dst_off = @pcm_frames * @channels
        n = take * @channels
        @pcm_buf[dst_off, n].copy_from(samples[src_off, n])

        @pcm_frames += take
        cursor += take

        if @pcm_frames == SAMPLES_PER_FRAME
          frame = encode_frame(@pcm_buf)
          @io.write(frame)
          @frames_written += SAMPLES_PER_FRAME
          @pcm_frames = 0
        end
      end
    end

    # Flushes any remaining buffered PCM samples (zero-padded to 1536 frames) as a final
    # AC-3 frame, flushes the underlying `IO`, and marks the encoder finished.
    def finish : Nil
      return if @finished
      if @pcm_frames > 0
        frame = encode_frame(@pcm_buf[0, @pcm_frames * @channels])
        @io.write(frame)
        @frames_written += @pcm_frames
        @pcm_frames = 0
      end
      @io.flush
      @finished = true
    end

    # Alias for `#finish`.
    def close : Nil
      finish
    end

    private def default_bitrate(channels : Int32) : Int32
      case channels
      when 1    then 96_000
      when 2    then 192_000
      when 3, 4 then 256_000
      else           384_000
      end
    end

    private def default_chbwcod : Int32
      br_per_ch = @bitrate // @nfchans
      if br_per_ch >= 112_000
        56 # endmant = 241 (~22.6 kHz @ 48 kHz)
      elsif br_per_ch >= 80_000
        48 # endmant = 217 (~20.3 kHz @ 48 kHz)
      elsif br_per_ch >= 64_000
        40 # endmant = 193 (~18.1 kHz @ 48 kHz)
      elsif br_per_ch >= 48_000
        32 # endmant = 169 (~15.8 kHz @ 48 kHz)
      elsif br_per_ch >= 32_000
        20 # endmant = 133 (~12.5 kHz @ 48 kHz)
      else
        12 # endmant = 109 (~10.2 kHz @ 48 kHz)
      end
    end

    @[AlwaysInline]
    private def raw_exp(val : Float64) : Int32
      a = val.abs
      return 24 if a <= 5.960464477539063e-8 # 2^-24
      _, p = Math.frexp(a)
      e = -p
      e = 0 if e < 0
      e = 24 if e > 24
      e
    end

    private def select_and_encode_exponents! : Nil
      br_per_ch = @bitrate // @nfchans

      # Initial adaptive exponent strategy per channel
      @nfchans.times do |ch|
        em = @endmant[ch]
        is_anchor = StaticArray(Bool, 6).new(false)
        is_anchor[0] = true
        anchor = 0

        blk = 1
        while blk < BLOCKS_PER_FRAME
          diff_sum = 0
          re_cur = @raw_exps[blk][ch]
          re_anc = @raw_exps[anchor][ch]
          k = 0
          while k < em
            diff_sum += (re_cur[k] - re_anc[k]).abs
            k += 1
          end
          if diff_sum * 4 < em * 5 # mean diff < 1.25 -> share exponents
            is_anchor[blk] = false
          else
            is_anchor[blk] = true
            anchor = blk
          end
          blk += 1
        end

        blk = 0
        while blk < BLOCKS_PER_FRAME
          run = 1
          while blk + run < BLOCKS_PER_FRAME && !is_anchor[blk + run]
            run += 1
          end
          strat = if run >= 3
                    EXP_D15
                  elsif run == 2
                    EXP_D25
                  else
                    br_per_ch >= 64_000 ? EXP_D25 : EXP_D45
                  end
          @chexpstr[blk][ch] = strat
          r = 1
          while r < run
            @chexpstr[blk + r][ch] = EXP_REUSE
            r += 1
          end
          blk += run
        end
      end

      if @lfeon
        @lfeexpstr[0] = EXP_D15
        (1...BLOCKS_PER_FRAME).each { |blk| @lfeexpstr[blk] = EXP_REUSE }
      end

      # Ensure fixed + exponent bits leave comfortable room for mantissas
      frame_payload_limit = @frame_bytes * 8 - 18
      target_max_fixed = (frame_payload_limit * 45) // 100

      # Step 1: downgrade D15 -> D25 if over target
      if compute_fixed_bits > target_max_fixed
        BLOCKS_PER_FRAME.times do |blk|
          @nfchans.times do |ch|
            @chexpstr[blk][ch] = EXP_D25 if @chexpstr[blk][ch] == EXP_D15
          end
        end
      end

      # Step 2: downgrade D25 -> D45 if still over target
      if compute_fixed_bits > target_max_fixed
        BLOCKS_PER_FRAME.times do |blk|
          @nfchans.times do |ch|
            @chexpstr[blk][ch] = EXP_D45 if @chexpstr[blk][ch] == EXP_D25
          end
        end
      end

      # Step 3: share across all 6 blocks (only block 0 carries D45) if still over target
      if compute_fixed_bits > target_max_fixed
        @nfchans.times do |ch|
          @chexpstr[0][ch] = EXP_D45
          (1...BLOCKS_PER_FRAME).each { |blk| @chexpstr[blk][ch] = EXP_REUSE }
        end
      end

      # Step 4: reduce bandwidth if extreme low-bitrate multichannel still exceeds limit
      while compute_fixed_bits > frame_payload_limit - 32 && @chbwcod[0] > 0
        @nfchans.times do |ch|
          @chbwcod[ch] = Math.max(0, @chbwcod[ch] - 8)
          @endmant[ch] = ((@chbwcod[ch] + 12) * 3) + 37
        end
      end

      # Encode exponents for each full-bandwidth channel
      @nfchans.times do |ch|
        em = @endmant[ch]
        blk = 0
        while blk < BLOCKS_PER_FRAME
          strat = @chexpstr[blk][ch]
          run = 1
          while blk + run < BLOCKS_PER_FRAME && @chexpstr[blk + run][ch] == EXP_REUSE
            run += 1
          end

          # Elementwise minimum across all blocks sharing this exponent set (prevents clipping)
          k = 0
          while k < em
            m = @raw_exps[blk][ch][k]
            r = 1
            while r < run
              v = @raw_exps[blk + r][ch][k]
              m = v if v < m
              r += 1
            end
            @min_exp[k] = m
            k += 1
          end

          encode_channel_exponents(blk, ch, strat, em, run)
          blk += run
        end
      end

      # Encode LFE exponents (7 bins, D15 on block 0, shared across blocks 0..5)
      if @lfeon
        7.times do |k|
          m = @raw_exps[0][@nfchans][k]
          (1...BLOCKS_PER_FRAME).each do |blk|
            v = @raw_exps[blk][@nfchans][k]
            m = v if v < m
          end
          @min_exp[k] = m
        end
        encode_channel_exponents(0, @nfchans, EXP_D15, 7, BLOCKS_PER_FRAME)
      end
    end

    # Differentially encodes `@min_exp[0...em]` for channel `ch` starting at block `blk`
    # and populates `@absexp`, `@exp_grps`, `@exp_ngrp`, and `@dec_exps[blk...blk+run][ch]`.
    private def encode_channel_exponents(blk : Int32, ch : Int32, expstr : Int32, em : Int32, run : Int32) : Nil
      grpsize = 1 << (expstr - 1)
      ngrps = (em + (3 * grpsize) - 4) // (3 * grpsize)
      n_steps = ngrps * 3

      absexp = @min_exp[0]
      absexp = 15 if absexp > 15

      # Compute target group exponents (minimum over each grpsize bins starting at bin 1)
      d = 0
      while d < n_steps
        bin_start = 1 + d * grpsize
        bin_end = bin_start + grpsize
        bin_end = em if bin_end > em
        m = 24
        b = bin_start
        while b < bin_end
          v = @min_exp[b]
          m = v if v < m
          b += 1
        end
        @grp_exp[d] = m
        d += 1
      end

      # Backward pass: guarantee prev <= next + 2 (so diff >= -2 never overflows)
      d = n_steps - 1
      while d > 0
        lim = @grp_exp[d] + 2
        @grp_exp[d - 1] = lim if @grp_exp[d - 1] > lim
        d -= 1
      end
      if n_steps > 0
        lim0 = @grp_exp[0] + 2
        absexp = lim0 if absexp > lim0
      end
      absexp = 0 if absexp < 0
      absexp = 15 if absexp > 15

      # Forward pass: guarantee next <= prev + 2 (so diff in -2..+2), pack 3 diffs into 7-bit groups
      prev = absexp
      grps = @exp_grps[blk][ch]
      g = 0
      while g < ngrps
        d0_target = @grp_exp[g * 3]
        e0 = d0_target < prev + 2 ? d0_target : prev + 2
        e0 = 24 if e0 > 24
        diff0 = e0 - prev
        prev = e0

        d1_target = @grp_exp[g * 3 + 1]
        e1 = d1_target < prev + 2 ? d1_target : prev + 2
        e1 = 24 if e1 > 24
        diff1 = e1 - prev
        prev = e1

        d2_target = @grp_exp[g * 3 + 2]
        e2 = d2_target < prev + 2 ? d2_target : prev + 2
        e2 = 24 if e2 > 24
        diff2 = e2 - prev
        prev = e2

        grps[g] = (diff0 + 2) * 25 + (diff1 + 2) * 5 + (diff2 + 2)
        @grp_exp[g * 3] = e0
        @grp_exp[g * 3 + 1] = e1
        @grp_exp[g * 3 + 2] = e2
        g += 1
      end

      @absexp[blk][ch] = absexp
      @exp_ngrp[blk][ch] = ngrps

      # Reconstruct exact decoded exponents matching FrameDecoder#decode_exponents
      dst0 = @dec_exps[blk][ch]
      dst0[0] = absexp
      pos = 1
      d = 0
      while d < n_steps
        ev = @grp_exp[d]
        gs = 0
        while gs < grpsize
          dst0[pos] = ev if pos < 256
          pos += 1
          gs += 1
        end
        d += 1
      end

      # Copy decoded exponents to all reused blocks in this run
      r = 1
      while r < run
        dst = @dec_exps[blk + r][ch]
        k = 0
        while k < em
          dst[k] = dst0[k]
          k += 1
        end
        r += 1
      end
    end

    # Computes exact bit count of SyncInfo + BSI + all 6 audio block headers + exponents.
    private def compute_fixed_bits : Int32
      # SyncInfo: syncword(16) + crc1(16) + fscod(2) + frmsizecod(6) = 40
      bits = 40

      # BSI: bsid(5) + bsmod(3) + acmod(3)
      bits += 11
      bits += 2 if (@acmod & 1) != 0 && @acmod != 1 # cmixlev
      bits += 2 if (@acmod & 4) != 0                # surmixlev
      bits += 2 if @acmod == 2                      # dsurmod
      # lfeon(1) + dialnorm(5) + compre(1) + langcode(1) + audprodie(1) +
      # copyrightb(1) + origbs(1) + timecod1e(1) + timecod2e(1) + addbsie(1) = 14
      bits += 14

      BLOCKS_PER_FRAME.times do |blk|
        # blksw + dithflag + dynrnge(0)
        bits += @nfchans * 2 + 1
        # cplstre (+ cplinu=0 in blk 0)
        bits += (blk == 0) ? 2 : 1
        # rematstr (+ 4 rematflg=0 in blk 0 for stereo)
        if @acmod == 2
          bits += (blk == 0) ? 5 : 1
        end
        # chexpstr (2 bits * nfchans) + lfeexpstr (1 bit if lfeon)
        bits += @nfchans * 2 + (@lfeon ? 1 : 0)

        # chbwcod + exponents + gainrng for non-reused fbw channels
        @nfchans.times do |ch|
          strat = @chexpstr[blk][ch]
          if strat != EXP_REUSE
            grpsize = 1 << (strat - 1)
            ngrps = (@endmant[ch] + (3 * grpsize) - 4) // (3 * grpsize)
            bits += 6 + 4 + ngrps * 7 + 2
          end
        end

        # LFE exponents (absexp 4 + 2 * 7 = 18 bits when not reused)
        if @lfeon && @lfeexpstr[blk] != EXP_REUSE
          bits += 18
        end

        # baie (+ 11 bits in blk 0)
        bits += (blk == 0) ? 12 : 1
        # snroffste (+ 6 + 7*nfchans + (lfeon ? 7 : 0) in blk 0)
        if blk == 0
          bits += 1 + 6 + @nfchans * 7 + (@lfeon ? 7 : 0)
        else
          bits += 1
        end
        # deltbaie(0) + skiple(0)
        bits += 2
      end

      bits
    end

    # Runs shared A/52 §7.2 bit allocation for all blocks and channels at `(csnroffst, fsnroffst)`.
    private def compute_all_baps(csnroffst : Int32, fsnroffst : Int32) : Nil
      sdecay = Tables::SLOW_DECAY[SDCYCOD]
      fdecay = Tables::FAST_DECAY[FDCYCOD]
      sgain = Tables::SLOW_GAIN[SGAINCOD]
      dbknee = Tables::DB_PER_BIT[DBPBCOD]
      floor = Tables::FLOOR_TAB[FLOORCOD]
      fgain = Tables::FAST_GAIN[FGAINCOD]

      BLOCKS_PER_FRAME.times do |blk|
        @nfchans.times do |ch|
          @bit_alloc.compute_bap(
            start: 0,
            stop: @endmant[ch],
            exps: @dec_exps[blk][ch],
            bap: @bap[blk][ch],
            fscod: @fscod,
            sdecay: sdecay,
            fdecay: fdecay,
            sgain: sgain,
            dbknee: dbknee,
            floor: floor,
            fgain: fgain,
            csnroffst: csnroffst,
            fsnroffst: fsnroffst,
          )
        end

        if @lfeon
          @bit_alloc.compute_bap(
            start: 0,
            stop: 7,
            exps: @dec_exps[blk][@nfchans],
            bap: @bap[blk][@nfchans],
            fscod: @fscod,
            sdecay: sdecay,
            fdecay: fdecay,
            sgain: sgain,
            dbknee: dbknee,
            floor: floor,
            fgain: fgain,
            csnroffst: csnroffst,
            fsnroffst: fsnroffst,
          )
        end
      end
    end

    # Counts exact mantissa bits across all 6 blocks including per-block q3/q5/q11 grouping.
    private def count_mantissa_bits : Int32
      total = 0
      BLOCKS_PER_FRAME.times do |blk|
        n1 = 0
        n2 = 0
        n4 = 0
        blk_bits = 0

        @nfchans.times do |ch|
          bap = @bap[blk][ch]
          em = @endmant[ch]
          i = 0
          while i < em
            b = bap[i]
            case b
            when 0 then nil
            when 1 then n1 += 1
            when 2 then n2 += 1
            when 3 then blk_bits += 3
            when 4 then n4 += 1
            when 5 then blk_bits += 4
            else        blk_bits += Tables::ASYM_BITS[b]
            end
            i += 1
          end
        end

        if @lfeon
          bap = @bap[blk][@nfchans]
          7.times do |i|
            b = bap[i]
            case b
            when 0 then nil
            when 1 then n1 += 1
            when 2 then n2 += 1
            when 3 then blk_bits += 3
            when 4 then n4 += 1
            when 5 then blk_bits += 4
            else        blk_bits += Tables::ASYM_BITS[b]
            end
          end
        end

        blk_bits += ((n1 + 2) // 3) * 5
        blk_bits += ((n2 + 2) // 3) * 7
        blk_bits += ((n4 + 1) // 2) * 7
        total += blk_bits
      end
      total
    end

    # Binary search over the 1024 monotonic SNR offset steps (0..1023) to maximize
    # allocated mantissa bits without exceeding `avail_mant_bits`.
    private def find_best_snr_offset(avail_mant_bits : Int32) : Int32
      return 0 if avail_mant_bits <= 0

      lo = 0
      hi = 1023
      best = 0
      while lo <= hi
        mid = (lo + hi) >> 1
        compute_all_baps(mid >> 4, mid & 0xF)
        needed = count_mantissa_bits
        if needed <= avail_mant_bits
          best = mid
          lo = mid + 1
        else
          hi = mid - 1
        end
      end
      best
    end

    private def write_sync_and_bsi(bw : BitWriter) : Nil
      # SyncInfo
      bw.write_bits(0x0B77, 16) # syncword
      bw.write_bits(0, 16)      # crc1 placeholder (backpatched)
      bw.write_bits(@fscod, 2)
      bw.write_bits(@frmsizecod, 6)

      # BSI
      bw.write_bits(8, 5) # bsid = 8 (standard ATSC A/52 AC-3)
      bw.write_bits(0, 3) # bsmod = 0 (complete main)
      bw.write_bits(@acmod, 3)
      bw.write_bits(0, 2) if (@acmod & 1) != 0 && @acmod != 1 # cmixlev (-3.0 dB)
      bw.write_bits(0, 2) if (@acmod & 4) != 0                # surmixlev (-3.0 dB)
      bw.write_bits(0, 2) if @acmod == 2                      # dsurmod (not indicated)
      bw.write_bool(@lfeon)
      bw.write_bits(31, 5) # dialnorm = -31 dB (unity gain)
      bw.write_bool(false) # compre
      bw.write_bool(false) # langcode
      bw.write_bool(false) # audprodie
      bw.write_bool(false) # copyrightb
      bw.write_bool(true)  # origbs
      bw.write_bool(false) # timecod1e
      bw.write_bool(false) # timecod2e
      bw.write_bool(false) # addbsie
    end

    private def write_audio_block(bw : BitWriter, blk : Int32, csnroffst : Int32, fsnroffst : Int32) : Nil
      # 1. Block switch & dither flags
      @nfchans.times { bw.write_bool(false) } # blksw = 0 (512-pt long MDCT)
      @nfchans.times { |ch| bw.write_bool(@dithflag[blk][ch]) }

      # 2. Dynamic range control
      bw.write_bool(false) # dynrnge = 0

      # 3. Coupling strategy (disabled)
      if blk == 0
        bw.write_bool(true)  # cplstre = 1
        bw.write_bool(false) # cplinu = 0
      else
        bw.write_bool(false) # cplstre = 0
      end

      # 4. Stereo rematrixing (disabled)
      if @acmod == 2
        if blk == 0
          bw.write_bool(true) # rematstr = 1
          4.times { bw.write_bool(false) }
        else
          bw.write_bool(false) # rematstr = 0
        end
      end

      # 5. Exponent strategies
      @nfchans.times { |ch| bw.write_bits(@chexpstr[blk][ch], 2) }
      bw.write_bit(@lfeexpstr[blk]) if @lfeon

      # 6. Bandwidth codes
      @nfchans.times do |ch|
        if @chexpstr[blk][ch] != EXP_REUSE
          bw.write_bits(@chbwcod[ch], 6)
        end
      end

      # 7. Exponents
      @nfchans.times do |ch|
        if @chexpstr[blk][ch] != EXP_REUSE
          bw.write_bits(@absexp[blk][ch], 4)
          grps = @exp_grps[blk][ch]
          ng = @exp_ngrp[blk][ch]
          g = 0
          while g < ng
            bw.write_bits(grps[g], 7)
            g += 1
          end
          bw.write_bits(0, 2) # gainrng
        end
      end

      if @lfeon && @lfeexpstr[blk] != EXP_REUSE
        bw.write_bits(@absexp[blk][@nfchans], 4)
        grps = @exp_grps[blk][@nfchans]
        2.times { |g| bw.write_bits(grps[g], 7) }
      end

      # 8. Bit allocation parameters
      if blk == 0
        bw.write_bool(true) # baie = 1
        bw.write_bits(SDCYCOD, 2)
        bw.write_bits(FDCYCOD, 2)
        bw.write_bits(SGAINCOD, 2)
        bw.write_bits(DBPBCOD, 2)
        bw.write_bits(FLOORCOD, 3)

        bw.write_bool(true) # snroffste = 1
        bw.write_bits(csnroffst, 6)
        @nfchans.times do
          bw.write_bits(fsnroffst, 4)
          bw.write_bits(FGAINCOD, 3)
        end
        if @lfeon
          bw.write_bits(fsnroffst, 4)
          bw.write_bits(FGAINCOD, 3)
        end
      else
        bw.write_bool(false) # baie = 0
        bw.write_bool(false) # snroffste = 0
      end

      bw.write_bool(false) # deltbaie = 0
      bw.write_bool(false) # skiple = 0

      # 9. Mantissas (2-pass quantization & grouped packing matching A/52 §7.3)
      write_block_mantissas(bw, blk)
    end

    private def write_block_mantissas(bw : BitWriter, blk : Int32) : Nil
      @q3_list.clear
      @q5_list.clear
      @q11_list.clear

      total_ch = @nfchans + (@lfeon ? 1 : 0)

      # Pass 1: quantize all channels in block order and populate grouped queues
      total_ch.times do |ch|
        em = (ch < @nfchans) ? @endmant[ch] : 7
        c = @coeffs[blk][ch]
        exps = @dec_exps[blk][ch]
        bap = @bap[blk][ch]
        qa = @q_asym[ch]

        bin = 0
        while bin < em
          b = bap[bin]
          if b > 0
            scaled = Math.ldexp(c[bin], exps[bin])
            case b
            when 1
              idx = scaled < (-1.0 / 3.0) ? 0 : (scaled > (1.0 / 3.0) ? 2 : 1)
              @q3_list << idx
            when 2
              idx = (scaled * 2.5 + 2.0).round.to_i32.clamp(0, 4)
              @q5_list << idx
            when 3
              qa[bin] = (scaled * 3.5 + 3.0).round.to_i32.clamp(0, 6)
            when 4
              idx = (scaled * 5.5 + 5.0).round.to_i32.clamp(0, 10)
              @q11_list << idx
            when 5
              qa[bin] = (scaled * 7.5 + 7.0).round.to_i32.clamp(0, 14)
            else
              bits = Tables::ASYM_BITS[b]
              half = 1 << (bits - 1)
              qa[bin] = (scaled * half.to_f64).round.to_i32.clamp(-half, half - 1)
            end
          end
          bin += 1
        end
      end

      # Pass 2: emit grouped and individual mantissa codes in exact decoder read order
      q3_idx = 0
      q3_rem = 0
      q5_idx = 0
      q5_rem = 0
      q11_idx = 0
      q11_rem = 0

      total_ch.times do |ch|
        em = (ch < @nfchans) ? @endmant[ch] : 7
        bap = @bap[blk][ch]
        qa = @q_asym[ch]

        bin = 0
        while bin < em
          b = bap[bin]
          case b
          when 0
            # No mantissa bits
          when 1
            if q3_rem == 0
              v0 = @q3_list[q3_idx]
              v1 = (q3_idx + 1 < @q3_list.size) ? @q3_list[q3_idx + 1] : 1
              v2 = (q3_idx + 2 < @q3_list.size) ? @q3_list[q3_idx + 2] : 1
              bw.write_bits(v0 * 9 + v1 * 3 + v2, 5)
              q3_idx += 3
              q3_rem = 2
            else
              q3_rem -= 1
            end
          when 2
            if q5_rem == 0
              v0 = @q5_list[q5_idx]
              v1 = (q5_idx + 1 < @q5_list.size) ? @q5_list[q5_idx + 1] : 2
              v2 = (q5_idx + 2 < @q5_list.size) ? @q5_list[q5_idx + 2] : 2
              bw.write_bits(v0 * 25 + v1 * 5 + v2, 7)
              q5_idx += 3
              q5_rem = 2
            else
              q5_rem -= 1
            end
          when 3
            bw.write_bits(qa[bin], 3)
          when 4
            if q11_rem == 0
              v0 = @q11_list[q11_idx]
              v1 = (q11_idx + 1 < @q11_list.size) ? @q11_list[q11_idx + 1] : 5
              bw.write_bits(v0 * 11 + v1, 7)
              q11_idx += 2
              q11_rem = 1
            else
              q11_rem = 0
            end
          when 5
            bw.write_bits(qa[bin], 4)
          else
            bits = Tables::ASYM_BITS[b]
            mask = (1 << bits) - 1
            bw.write_bits(qa[bin] & mask, bits)
          end
          bin += 1
        end
      end
    end
  end
end
