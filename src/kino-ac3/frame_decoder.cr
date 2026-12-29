module Kino::AC3
  # Parsed AC-3 SyncInfo + BSI frame header.
  struct FrameInfo
    getter sample_rate : Int32
    getter fscod : Int32
    getter frmsizecod : Int32
    getter frame_bytes : Int32
    getter bitrate : Int32
    getter bsid : Int32
    getter bsmod : Int32
    getter acmod : Int32
    getter cmixlev : Int32
    getter surmixlev : Int32
    getter dsurmod : Int32
    getter lfeon : Bool
    getter dialnorm : Int32
    getter nfchans : Int32
    getter source_channels : Int32
    getter bsi_end_bit : Int32

    def initialize(
      @sample_rate : Int32,
      @fscod : Int32,
      @frmsizecod : Int32,
      @frame_bytes : Int32,
      @bitrate : Int32,
      @bsid : Int32,
      @bsmod : Int32,
      @acmod : Int32,
      @cmixlev : Int32,
      @surmixlev : Int32,
      @dsurmod : Int32,
      @lfeon : Bool,
      @dialnorm : Int32,
      @nfchans : Int32,
      @source_channels : Int32,
      @bsi_end_bit : Int32,
    )
    end
  end

  # Stateful ATSC A/52 AC-3 frame decoder (maintains overlap-add delay buffers across frames).
  class FrameDecoder
    SAMPLES_PER_BLOCK =  256
    BLOCKS_PER_FRAME  =    6
    SAMPLES_PER_FRAME = 1536

    EXP_REUSE = 0
    EXP_D15   = 1
    EXP_D25   = 2
    EXP_D45   = 3

    @imdct = IMDCT.new

    # Overlap-add delay buffers: 6 channels (up to 5 full-bandwidth + 1 LFE) x 256 samples
    @delay = Array(Array(Float64)).new(6) { Array(Float64).new(256, 0.0) }
    @coeffs = Array(Array(Float64)).new(6) { Array(Float64).new(256, 0.0) }
    @cpl_coeffs = Array(Float64).new(256, 0.0)
    @block_pcm = Array(Array(Float64)).new(6) { Array(Float64).new(256, 0.0) }

    # Per-channel exponents and bit allocation pointers
    @exps = Array(Array(Int32)).new(6) { Array(Int32).new(256, 0) }
    @cplexps = Array(Int32).new(256, 0)
    @bap = Array(Array(Int32)).new(6) { Array(Int32).new(256, 0) }
    @cplbap = Array(Int32).new(256, 0)

    # Scratch arrays for bit allocation
    @psd = Array(Int32).new(256, 0)
    @bndpsd = Array(Int32).new(50, 0)
    @excite = Array(Int32).new(50, 0)
    @mask = Array(Int32).new(50, 0)

    # Block-persistent state within a frame
    @blksw = StaticArray(Bool, 5).new(false)
    @dithflag = StaticArray(Bool, 5).new(true)
    @chincpl = StaticArray(Bool, 5).new(false)
    @cplinu : Bool = false
    @phsflginu : Bool = false
    @cplbegf : Int32 = 0
    @cplendf : Int32 = 0
    @ncplsubnd : Int32 = 0
    @cplstrtmant : Int32 = 0
    @cplendmant : Int32 = 0
    @ncplbnd : Int32 = 0
    @cplbndstrc = StaticArray(Bool, 18).new(false)
    @cplco = Array(Array(Float64)).new(5) { Array(Float64).new(18, 0.0) }
    @phsflg = StaticArray(Bool, 18).new(false)

    @nrematbnds : Int32 = 0
    @rematflg = StaticArray(Bool, 4).new(false)

    @endmant = StaticArray(Int32, 5).new(0)

    # Bit allocation parameters
    @sdecay : Int32 = 0
    @fdecay : Int32 = 0
    @sgain : Int32 = 0
    @dbknee : Int32 = 0
    @floor : Int32 = 0
    @csnroffst : Int32 = 0
    @cplfsnroffst : Int32 = 0
    @cplfgain : Int32 = 0
    @fsnroffst = StaticArray(Int32, 5).new(0)
    @fgain = StaticArray(Int32, 5).new(0)
    @lfefsnroffst : Int32 = 0
    @lfefgain : Int32 = 0
    @cplfleak : Int32 = 0
    @cplsleak : Int32 = 0

    # Delta bit allocation state
    @cpldeltbae : Int32 = 2
    @cpldeltnseg : Int32 = 0
    @cpldeltoffst = StaticArray(Int32, 8).new(0)
    @cpldeltlen = StaticArray(Int32, 8).new(0)
    @cpldeltba = StaticArray(Int32, 8).new(0)

    @deltbae = StaticArray(Int32, 5).new(2)
    @deltnseg = StaticArray(Int32, 5).new(0)
    @deltoffst = Array(Array(Int32)).new(5) { Array(Int32).new(8, 0) }
    @deltlen = Array(Array(Int32)).new(5) { Array(Int32).new(8, 0) }
    @deltba = Array(Array(Int32)).new(5) { Array(Int32).new(8, 0) }

    # Grouped mantissa unpacking queues (reset at start of each audio block)
    @q3_vals = StaticArray(Float64, 3).new(0.0)
    @q3_cnt : Int32 = 0
    @q5_vals = StaticArray(Float64, 3).new(0.0)
    @q5_cnt : Int32 = 0
    @q11_vals = StaticArray(Float64, 2).new(0.0)
    @q11_cnt : Int32 = 0

    # 16-bit LFSR for dithering (ATSC A/52 §7.3.4)
    @lfsr : UInt16 = 0x0001_u16

    # Last parsed frame info
    getter last_info : FrameInfo? = nil

    def reset : Nil
      @delay.each(&.fill(0.0))
      @lfsr = 0x0001_u16
      @last_info = nil
    end

    # Parses SyncInfo + BSI from the beginning of an AC-3 frame.
    def self.parse_header(data : Bytes) : FrameInfo
      if data.size < 7
        raise Error.new("AC-3 frame too short (#{data.size} bytes)")
      end

      if data[0] != 0x0B_u8 || data[1] != 0x77_u8
        raise Error.new("Invalid AC-3 sync word: 0x#{data[0].to_s(16)} 0x#{data[1].to_s(16)}")
      end

      br = BitReader.new(data)
      br.skip_bits(16) # syncword
      br.skip_bits(16) # crc1
      fscod = br.read_bits(2)
      frmsizecod = br.read_bits(6)

      if fscod >= 3
        raise Error.new("Invalid AC-3 sample rate code fscod=#{fscod}")
      end
      if frmsizecod >= 38
        raise Error.new("Invalid AC-3 frame size code frmsizecod=#{frmsizecod}")
      end

      sample_rate = Tables::SAMPLE_RATES[fscod]
      frame_bytes = Tables::FRAME_SIZE_WORDS[frmsizecod][fscod] * 2
      bitrate = Tables::BITRATES[frmsizecod >> 1] * 1000

      bsid = br.read_bits(5)
      if bsid > 8
        raise Error.new("Unsupported AC-3 bitstream ID bsid=#{bsid} (expected 0..8)")
      end

      bsmod = br.read_bits(3)
      acmod = br.read_bits(3)

      cmixlev = 0
      surmixlev = 0
      dsurmod = 0

      if (acmod & 1) != 0 && acmod != 1
        cmixlev = br.read_bits(2)
      end
      if (acmod & 4) != 0
        surmixlev = br.read_bits(2)
      end
      if acmod == 2
        dsurmod = br.read_bits(2)
      end

      lfeon = br.read_bool
      dialnorm = br.read_bits(5)

      if br.read_bool # compre
        br.skip_bits(8)
      end
      if br.read_bool # langcode
        br.skip_bits(8)
      end
      if br.read_bool   # audprodie
        br.skip_bits(7) # mixlevel (5) + roomtyp (2)
      end

      if acmod == 0
        br.skip_bits(5)                 # dialnorm2
        br.skip_bits(8) if br.read_bool # compr2e
        br.skip_bits(8) if br.read_bool # langcod2e
        br.skip_bits(7) if br.read_bool # audprodi2e
      end

      br.skip_bits(2) # copyrightb + origbs

      if br.read_bool # timecod1e (or xbsi1e for bsid == 6)
        br.skip_bits(14)
      end
      if br.read_bool # timecod2e (or xbsi2e for bsid == 6)
        br.skip_bits(14)
      end

      if br.read_bool # addbsie
        addbsil = br.read_bits(6)
        br.skip_bits((addbsil + 1) * 8)
      end

      nfchans = Tables::NFCHANS[acmod]
      source_channels = nfchans + (lfeon ? 1 : 0)

      FrameInfo.new(
        sample_rate: sample_rate,
        fscod: fscod,
        frmsizecod: frmsizecod,
        frame_bytes: frame_bytes,
        bitrate: bitrate,
        bsid: bsid,
        bsmod: bsmod,
        acmod: acmod,
        cmixlev: cmixlev,
        surmixlev: surmixlev,
        dsurmod: dsurmod,
        lfeon: lfeon,
        dialnorm: dialnorm,
        nfchans: nfchans,
        source_channels: source_channels,
        bsi_end_bit: br.bit_pos,
      )
    end

    # Decodes a single complete AC-3 frame (1536 PCM frames) into interleaved `Float32` samples.
    # When `downmix_stereo: true`, outputs 2 channels (Lo/Ro stereo downmix).
    # When `downmix_stereo: false`, outputs `source_channels` in standard SMPTE/WAV channel order.
    def decode_frame(data : Bytes, *, downmix_stereo : Bool = true) : Slice(Float32)
      info = FrameDecoder.parse_header(data)
      if data.size < info.frame_bytes
        raise Error.new("Truncated AC-3 frame: got #{data.size} bytes, expected #{info.frame_bytes}")
      end

      @last_info = info
      br = BitReader.new(data[0, info.frame_bytes])
      br.skip_bits(info.bsi_end_bit)

      out_channels = downmix_stereo ? 2 : info.source_channels
      output = Slice(Float32).new(SAMPLES_PER_FRAME * out_channels, 0.0_f32)

      # Reset frame-scoped state
      @cplinu = false
      @phsflginu = false
      @chincpl.fill(false)
      @cpldeltbae = 2
      @deltbae.fill(2)
      @rematflg.fill(false)

      BLOCKS_PER_FRAME.times do |blk|
        decode_audio_block(br, info, blk)
        write_block_pcm(output, blk, info, downmix_stereo)
      end

      output
    end

    private def decode_audio_block(br : BitReader, info : FrameInfo, blk : Int32) : Nil
      nfchans = info.nfchans
      acmod = info.acmod
      lfeon = info.lfeon
      fscod = info.fscod

      # 1. Block switch & dither flags
      nfchans.times { |ch| @blksw[ch] = br.read_bool }
      nfchans.times { |ch| @dithflag[ch] = br.read_bool }

      # 2. Dynamic range control (parsed to advance bitstream)
      if br.read_bool # dynrnge
        br.skip_bits(8)
      end
      if acmod == 0 && br.read_bool # dynrng2e
        br.skip_bits(8)
      end

      # 3. Coupling strategy
      cplstre = br.read_bool
      if cplstre
        @cplinu = br.read_bool
        if @cplinu
          nfchans.times { |ch| @chincpl[ch] = br.read_bool }
          @phsflginu = (acmod == 2) ? br.read_bool : false
          @cplbegf = br.read_bits(4)
          @cplendf = br.read_bits(4)
          @ncplsubnd = 3 + @cplendf - @cplbegf
          if @ncplsubnd < 1 || @ncplsubnd > 18
            raise Error.new("Invalid AC-3 coupling subband count: #{@ncplsubnd}")
          end
          @cplstrtmant = @cplbegf * 12 + 37
          @cplendmant = (@cplendf + 3) * 12 + 37

          @cplbndstrc[0] = false
          @ncplbnd = 1
          i = 1
          while i < @ncplsubnd
            flag = br.read_bool
            @cplbndstrc[i] = flag
            @ncplbnd += 1 unless flag
            i += 1
          end
        else
          @chincpl.fill(false)
          @phsflginu = false
        end
      end

      # 4. Coupling coordinates
      if @cplinu
        cplcoe_any = false
        nfchans.times do |ch|
          next unless @chincpl[ch]
          if br.read_bool # cplcoe
            cplcoe_any = true
            mstrcplco = br.read_bits(2) * 3
            @ncplbnd.times do |bnd|
              cplcoexp = br.read_bits(4)
              cplcomant = br.read_bits(4)
              if cplcoexp == 15
                mant = cplcomant
                exp = 14 + mstrcplco
              else
                mant = cplcomant + 16
                exp = cplcoexp + mstrcplco
              end
              @cplco[ch][bnd] = Math.ldexp(mant.to_f64, -(exp + 2))
            end
          end
        end

        if acmod == 2 && @phsflginu && cplcoe_any
          @ncplbnd.times do |bnd|
            @phsflg[bnd] = br.read_bool
          end
        end
      end

      # 5. Rematrixing (stereo only)
      if acmod == 2
        if br.read_bool # rematstr
          @nrematbnds = if !@cplinu || @cplbegf > 2
                          4
                        elsif @cplbegf > 0
                          3
                        else
                          2
                        end
          @nrematbnds.times { |bnd| @rematflg[bnd] = br.read_bool }
        end
      end

      # 6. Exponent strategies
      cplexpstr = @cplinu ? br.read_bits(2) : EXP_REUSE
      chexpstr = StaticArray(Int32, 5).new(EXP_REUSE)
      nfchans.times { |ch| chexpstr[ch] = br.read_bits(2) }
      lfeexpstr = lfeon ? br.read_bit : EXP_REUSE

      nfchans.times do |ch|
        if chexpstr[ch] != EXP_REUSE
          if @chincpl[ch]
            @endmant[ch] = @cplstrtmant
          else
            chbwcod = br.read_bits(6)
            if chbwcod > 60
              raise Error.new("Invalid AC-3 chbwcod=#{chbwcod}")
            end
            @endmant[ch] = ((chbwcod + 12) * 3) + 37
          end
        elsif @chincpl[ch]
          @endmant[ch] = @cplstrtmant
        end
      end

      # 7. Exponents
      if @cplinu && cplexpstr != EXP_REUSE
        grpsize = 1 << (cplexpstr - 1)
        ncplgrps = (@cplendmant - @cplstrtmant) // (3 * grpsize)
        absexp = br.read_bits(4) << 1
        decode_exponents(br, cplexpstr, ncplgrps, absexp, @cplexps, @cplstrtmant, store_first: false)
      end

      nfchans.times do |ch|
        if chexpstr[ch] != EXP_REUSE
          grpsize = 1 << (chexpstr[ch] - 1)
          nchgrps = (@endmant[ch] + (3 * grpsize) - 4) // (3 * grpsize)
          absexp = br.read_bits(4)
          decode_exponents(br, chexpstr[ch], nchgrps, absexp, @exps[ch], 0, store_first: true)
          br.skip_bits(2) # gainrng
        end
      end

      if lfeon && lfeexpstr != EXP_REUSE
        absexp = br.read_bits(4)
        decode_exponents(br, EXP_D15, 2, absexp, @exps[nfchans], 0, store_first: true)
      end

      # 8. Bit allocation parametric information
      if br.read_bool # baie
        @sdecay = Tables::SLOW_DECAY[br.read_bits(2)]
        @fdecay = Tables::FAST_DECAY[br.read_bits(2)]
        @sgain = Tables::SLOW_GAIN[br.read_bits(2)]
        @dbknee = Tables::DB_PER_BIT[br.read_bits(2)]
        @floor = Tables::FLOOR_TAB[br.read_bits(3)]
      end

      if br.read_bool # snroffste
        @csnroffst = br.read_bits(6)
        if @cplinu
          @cplfsnroffst = br.read_bits(4)
          @cplfgain = Tables::FAST_GAIN[br.read_bits(3)]
        end
        nfchans.times do |ch|
          @fsnroffst[ch] = br.read_bits(4)
          @fgain[ch] = Tables::FAST_GAIN[br.read_bits(3)]
        end
        if lfeon
          @lfefsnroffst = br.read_bits(4)
          @lfefgain = Tables::FAST_GAIN[br.read_bits(3)]
        end
      end

      if @cplinu && br.read_bool # cplleake
        @cplfleak = br.read_bits(3)
        @cplsleak = br.read_bits(3)
      end

      if br.read_bool # deltbaie
        @cpldeltbae = br.read_bits(2) if @cplinu
        nfchans.times { |ch| @deltbae[ch] = br.read_bits(2) }

        if @cplinu && @cpldeltbae == 1
          @cpldeltnseg = br.read_bits(3) + 1
          @cpldeltnseg.times do |seg|
            @cpldeltoffst[seg] = br.read_bits(5)
            @cpldeltlen[seg] = br.read_bits(4)
            @cpldeltba[seg] = br.read_bits(3)
          end
        end

        nfchans.times do |ch|
          if @deltbae[ch] == 1
            @deltnseg[ch] = br.read_bits(3) + 1
            @deltnseg[ch].times do |seg|
              @deltoffst[ch][seg] = br.read_bits(5)
              @deltlen[ch][seg] = br.read_bits(4)
              @deltba[ch][seg] = br.read_bits(3)
            end
          end
        end
      end

      # 9. Skip dummy data
      if br.read_bool # skiple
        skipl = br.read_bits(9)
        br.skip_bits(skipl * 8)
      end

      # 10. Run parametric bit allocation (A/52 §7.2)
      if @cplinu
        run_bit_allocation(
          start: @cplstrtmant,
          stop: @cplendmant,
          exps: @cplexps,
          bap: @cplbap,
          fscod: fscod,
          fgain: @cplfgain,
          fsnroffst: @cplfsnroffst,
          is_cpl: true,
          deltbae: @cpldeltbae,
          deltnseg: @cpldeltnseg,
          deltoffst: @cpldeltoffst.to_slice,
          deltlen: @cpldeltlen.to_slice,
          deltba: @cpldeltba.to_slice,
        )
      end

      nfchans.times do |ch|
        run_bit_allocation(
          start: 0,
          stop: @endmant[ch],
          exps: @exps[ch],
          bap: @bap[ch],
          fscod: fscod,
          fgain: @fgain[ch],
          fsnroffst: @fsnroffst[ch],
          is_cpl: false,
          deltbae: @deltbae[ch],
          deltnseg: @deltnseg[ch],
          deltoffst: @deltoffst[ch],
          deltlen: @deltlen[ch],
          deltba: @deltba[ch],
        )
      end

      if lfeon
        run_bit_allocation(
          start: 0,
          stop: 7,
          exps: @exps[nfchans],
          bap: @bap[nfchans],
          fscod: fscod,
          fgain: @lfefgain,
          fsnroffst: @lfefsnroffst,
          is_cpl: false,
          deltbae: 2,
          deltnseg: 0,
          deltoffst: @cpldeltoffst.to_slice,
          deltlen: @cpldeltlen.to_slice,
          deltba: @cpldeltba.to_slice,
        )
      end

      # 11. Decode quantized mantissas (A/52 §7.3)
      @q3_cnt = 0
      @q5_cnt = 0
      @q11_cnt = 0
      got_cplchan = false

      nfchans.times do |ch|
        c = @coeffs[ch]
        c.fill(0.0)
        decode_mantissas(br, 0, @endmant[ch], @exps[ch], @bap[ch], c, @dithflag[ch])

        if @cplinu && @chincpl[ch] && !got_cplchan
          @cpl_coeffs.fill(0.0)
          decode_mantissas(br, @cplstrtmant, @cplendmant, @cplexps, @cplbap, @cpl_coeffs, false)
          got_cplchan = true
        end
      end

      if lfeon
        lfe_c = @coeffs[nfchans]
        lfe_c.fill(0.0)
        decode_mantissas(br, 0, 7, @exps[nfchans], @bap[nfchans], lfe_c, false)
      end

      # 12. Uncouple coupling channel into coupled channels (A/52 §7.4.2)
      if @cplinu
        nfchans.times do |ch|
          next unless @chincpl[ch]
          c = @coeffs[ch]
          dith = @dithflag[ch]
          bin = @cplstrtmant
          bnd = -1
          @ncplsubnd.times do |subnd|
            bnd += 1 if subnd == 0 || !@cplbndstrc[subnd]
            coord = @cplco[ch][bnd]
            if acmod == 2 && ch == 1 && @phsflginu && @phsflg[bnd]
              coord = -coord
            end
            12.times do |k|
              b = bin + k
              if @cplbap[b] == 0 && dith
                c[b] = next_dither * Tables::EXP_SCALE[@cplexps[b]] * coord
              else
                c[b] = @cpl_coeffs[b] * coord
              end
            end
            bin += 12
          end
        end
      end

      # 13. Stereo rematrixing (A/52 §7.5)
      if acmod == 2
        c0 = @coeffs[0]
        c1 = @coeffs[1]
        limit = Math.min(@endmant[0], @endmant[1])
        @nrematbnds.times do |bnd|
          next unless @rematflg[bnd]
          s, e = Tables::REMAT_BANDS[bnd]
          e = limit if e > limit
          b = s
          while b < e
            l = c0[b]
            r = c1[b]
            c0[b] = l + r
            c1[b] = l - r
            b += 1
          end
        end
      end

      # 14. IMDCT + KBD window + overlap-add (A/52 §7.9)
      nfchans.times do |ch|
        if @blksw[ch]
          @imdct.imdct_256(@coeffs[ch].to_unsafe, @delay[ch].to_unsafe, @block_pcm[ch].to_unsafe)
        else
          @imdct.imdct_512(@coeffs[ch].to_unsafe, @delay[ch].to_unsafe, @block_pcm[ch].to_unsafe)
        end
      end

      if lfeon
        @imdct.imdct_512(@coeffs[nfchans].to_unsafe, @delay[nfchans].to_unsafe, @block_pcm[nfchans].to_unsafe)
      end
    end

    private def decode_exponents(
      br : BitReader,
      expstr : Int32,
      ngrps : Int32,
      absexp : Int32,
      dst : Array(Int32),
      offset : Int32,
      *,
      store_first : Bool,
    ) : Nil
      grpsize = 1 << (expstr - 1)
      prev = absexp
      pos = offset
      if store_first
        dst[pos] = prev
        pos += 1
      end

      ngrps.times do
        code = br.read_bits(7)
        if code >= 125
          raise Error.new("Invalid AC-3 exponent group code: #{code}")
        end
        diffs = Tables::UNGROUP_EXP[code]
        3.times do |k|
          prev += diffs[k]
          prev = 0 if prev < 0
          prev = 24 if prev > 24
          grpsize.times do
            dst[pos] = prev if pos < dst.size
            pos += 1
          end
        end
      end
    end

    # ATSC A/52 §7.2.2 parametric bit allocation.
    private def run_bit_allocation(
      *,
      start : Int32,
      stop : Int32,
      exps : Array(Int32),
      bap : Array(Int32),
      fscod : Int32,
      fgain : Int32,
      fsnroffst : Int32,
      is_cpl : Bool,
      deltbae : Int32,
      deltnseg : Int32,
      deltoffst,
      deltlen,
      deltba,
    ) : Nil
      if @csnroffst == 0 && fsnroffst == 0
        i = start
        while i < stop
          bap[i] = 0
          i += 1
        end
        return
      end

      snroffset = (((@csnroffst - 15) << 4) + fsnroffst) << 2

      # Step 1: Exponent PSD
      i = start
      while i < stop
        @psd[i] = 3072 - (exps[i] << 7)
        i += 1
      end

      # Step 2: Integrate PSD into masking bands
      bin = start
      band = Tables::MASK_TAB[start]
      while bin < stop
        lastbin = Tables::BAND_START[band] + Tables::BAND_SIZE[band]
        lastbin = stop if lastbin > stop
        v = @psd[bin]
        bin += 1
        while bin < lastbin
          v = logadd(v, @psd[bin])
          bin += 1
        end
        @bndpsd[band] = v
        band += 1
      end

      # Step 3: Excitation function
      bndstrt = Tables::MASK_TAB[start]
      bndend = Tables::MASK_TAB[stop - 1] + 1
      fastleak = 0
      slowleak = 0

      if bndstrt == 0
        lowcomp = 0
        lowcomp = calc_lowcomp(lowcomp, @bndpsd[0], @bndpsd[1], 0)
        @excite[0] = @bndpsd[0] - fgain - lowcomp
        lowcomp = calc_lowcomp(lowcomp, @bndpsd[1], @bndpsd[2], 1)
        @excite[1] = @bndpsd[1] - fgain - lowcomp
        begin_band = 7
        b = 2
        while b < 7
          if !(stop == 7 && b == 6)
            lowcomp = calc_lowcomp(lowcomp, @bndpsd[b], @bndpsd[b + 1], b)
          end
          fastleak = @bndpsd[b] - fgain
          slowleak = @bndpsd[b] - @sgain
          @excite[b] = fastleak - lowcomp
          if !(stop == 7 && b == 6)
            if @bndpsd[b] <= @bndpsd[b + 1]
              begin_band = b + 1
              break
            end
          end
          b += 1
        end

        end1 = bndend < 22 ? bndend : 22
        b = begin_band
        while b < end1
          if !(stop == 7 && b == 6)
            lowcomp = calc_lowcomp(lowcomp, @bndpsd[b], @bndpsd[b + 1], b)
          end
          fastleak -= @fdecay
          fl_cand = @bndpsd[b] - fgain
          fastleak = fl_cand if fl_cand > fastleak
          slowleak -= @sdecay
          sl_cand = @bndpsd[b] - @sgain
          slowleak = sl_cand if sl_cand > slowleak
          ex1 = fastleak - lowcomp
          @excite[b] = ex1 > slowleak ? ex1 : slowleak
          b += 1
        end
        begin_band = 22
      else
        begin_band = bndstrt
        fastleak = (@cplfleak << 8) + 768
        slowleak = (@cplsleak << 8) + 768
      end

      b = begin_band
      while b < bndend
        fastleak -= @fdecay
        fl_cand = @bndpsd[b] - fgain
        fastleak = fl_cand if fl_cand > fastleak
        slowleak -= @sdecay
        sl_cand = @bndpsd[b] - @sgain
        slowleak = sl_cand if sl_cand > slowleak
        @excite[b] = fastleak > slowleak ? fastleak : slowleak
        b += 1
      end

      # Step 4: Masking curve
      b = bndstrt
      while b < bndend
        ex = @excite[b]
        if @bndpsd[b] < @dbknee
          ex += (@dbknee - @bndpsd[b]) >> 2
        end
        hth = Tables::HEARING_THRESH[b][fscod]
        @mask[b] = ex > hth ? ex : hth
        b += 1
      end

      # Step 5: Delta bit allocation (0 = reuse, 1 = new)
      if deltbae == 0 || deltbae == 1
        band_idx = bndstrt
        seg = 0
        while seg < deltnseg
          band_idx += deltoffst[seg]
          dba = deltba[seg]
          delta = dba >= 4 ? (dba - 3) << 7 : (dba - 4) << 7
          len = deltlen[seg]
          k = 0
          while k < len
            @mask[band_idx] += delta if band_idx < 50
            band_idx += 1
            k += 1
          end
          seg += 1
        end
      end

      # Step 6: Compute BAP
      i = start
      j = Tables::MASK_TAB[start]
      while i < stop
        lastbin = Tables::BAND_START[j] + Tables::BAND_SIZE[j]
        lastbin = stop if lastbin > stop
        m = @mask[j] - snroffset - @floor
        m = 0 if m < 0
        m = (m & 0x1fe0) + @floor
        while i < lastbin
          address = (@psd[i] - m) >> 5
          address = 0 if address < 0
          address = 63 if address > 63
          bap[i] = Tables::BAP_TAB[address]
          i += 1
        end
        j += 1
      end
    end

    @[AlwaysInline]
    private def logadd(a : Int32, b : Int32) : Int32
      c = a - b
      addr = (c < 0 ? -c : c) >> 1
      addr = 255 if addr > 255
      c >= 0 ? (a + Tables::LOG_ADD_TAB[addr]) : (b + Tables::LOG_ADD_TAB[addr])
    end

    @[AlwaysInline]
    private def calc_lowcomp(a : Int32, b0 : Int32, b1 : Int32, bin : Int32) : Int32
      if bin < 7
        if (b0 + 256) == b1
          384
        elsif b0 > b1
          v = a - 64
          v > 0 ? v : 0
        else
          a
        end
      elsif bin < 20
        if (b0 + 256) == b1
          320
        elsif b0 > b1
          v = a - 64
          v > 0 ? v : 0
        else
          a
        end
      else
        v = a - 128
        v > 0 ? v : 0
      end
    end

    # Decodes mantissas and applies exponent scaling for bins [start...stop].
    private def decode_mantissas(
      br : BitReader,
      start : Int32,
      stop : Int32,
      exps : Array(Int32),
      bap : Array(Int32),
      coeffs : Array(Float64),
      dithflag : Bool,
    ) : Nil
      bin = start
      while bin < stop
        b = bap[bin]
        mant = case b
               when 0
                 dithflag ? next_dither : 0.0
               when 1
                 if @q3_cnt == 0
                   code = br.read_bits(5)
                   @q3_vals[0] = Tables::Q3_TAB[code // 9]
                   @q3_vals[1] = Tables::Q3_TAB[(code // 3) % 3]
                   @q3_vals[2] = Tables::Q3_TAB[code % 3]
                   @q3_cnt = 2
                   @q3_vals[0]
                 else
                   idx = 3 - @q3_cnt
                   @q3_cnt -= 1
                   @q3_vals[idx]
                 end
               when 2
                 if @q5_cnt == 0
                   code = br.read_bits(7)
                   @q5_vals[0] = Tables::Q5_TAB[code // 25]
                   @q5_vals[1] = Tables::Q5_TAB[(code // 5) % 5]
                   @q5_vals[2] = Tables::Q5_TAB[code % 5]
                   @q5_cnt = 2
                   @q5_vals[0]
                 else
                   idx = 3 - @q5_cnt
                   @q5_cnt -= 1
                   @q5_vals[idx]
                 end
               when 3
                 Tables::Q7_TAB[br.read_bits(3)]
               when 4
                 if @q11_cnt == 0
                   code = br.read_bits(7)
                   @q11_vals[0] = Tables::Q11_TAB[code // 11]
                   @q11_vals[1] = Tables::Q11_TAB[code % 11]
                   @q11_cnt = 1
                   @q11_vals[0]
                 else
                   @q11_cnt = 0
                   @q11_vals[1]
                 end
               when 5
                 Tables::Q15_TAB[br.read_bits(4)]
               else
                 bits = Tables::ASYM_BITS[b]
                 val = br.read_signed_bits(bits)
                 Math.ldexp(val.to_f64, -(bits - 1))
               end

        coeffs[bin] = mant * Tables::EXP_SCALE[exps[bin]]
        bin += 1
      end
    end

    # ATSC A/52 §7.3.4 16-bit LFSR dithering scaled to [-1/sqrt(2), +1/sqrt(2)].
    @[AlwaysInline]
    private def next_dither : Float64
      bit = ((@lfsr >> 15) ^ (@lfsr >> 14) ^ (@lfsr >> 11) ^ @lfsr) & 1_u16
      @lfsr = (@lfsr << 1) | bit
      signed = @lfsr.to_i16!
      signed.to_f64 * (0.7071067811865476 / 32768.0)
    end

    # Mixes/interleaves the 256 decoded PCM samples of block `blk` into `output`.
    private def write_block_pcm(
      output : Slice(Float32),
      blk : Int32,
      info : FrameInfo,
      downmix_stereo : Bool,
    ) : Nil
      acmod = info.acmod
      nfchans = info.nfchans
      lfeon = info.lfeon
      base_sample = blk * SAMPLES_PER_BLOCK

      if downmix_stereo
        clev = Tables::CMIXLEV[info.cmixlev]
        slev = Tables::SURMIXLEV[info.surmixlev]
        out_idx = base_sample * 2

        case acmod
        when 1 # 1/0 (C)
          c = @block_pcm[0]
          256.times do |i|
            v = c[i].to_f32
            output[out_idx] = v
            output[out_idx + 1] = v
            out_idx += 2
          end
        when 0, 2 # 1+1 or 2/0 (L, R)
          l = @block_pcm[0]
          r = @block_pcm[1]
          256.times do |i|
            output[out_idx] = l[i].to_f32
            output[out_idx + 1] = r[i].to_f32
            out_idx += 2
          end
        when 3 # 3/0 (L, C, R)
          l = @block_pcm[0]
          c = @block_pcm[1]
          r = @block_pcm[2]
          norm = 1.0 / (1.0 + clev)
          256.times do |i|
            cv = clev * c[i]
            output[out_idx] = ((l[i] + cv) * norm).to_f32
            output[out_idx + 1] = ((r[i] + cv) * norm).to_f32
            out_idx += 2
          end
        when 4 # 2/1 (L, R, S)
          l = @block_pcm[0]
          r = @block_pcm[1]
          s = @block_pcm[2]
          s_eff = slev * 0.7071067811865476
          norm = 1.0 / (1.0 + s_eff)
          256.times do |i|
            sv = s_eff * s[i]
            output[out_idx] = ((l[i] + sv) * norm).to_f32
            output[out_idx + 1] = ((r[i] + sv) * norm).to_f32
            out_idx += 2
          end
        when 5 # 3/1 (L, C, R, S)
          l = @block_pcm[0]
          c = @block_pcm[1]
          r = @block_pcm[2]
          s = @block_pcm[3]
          s_eff = slev * 0.7071067811865476
          norm = 1.0 / (1.0 + clev + s_eff)
          256.times do |i|
            cv = clev * c[i]
            sv = s_eff * s[i]
            output[out_idx] = ((l[i] + cv + sv) * norm).to_f32
            output[out_idx + 1] = ((r[i] + cv + sv) * norm).to_f32
            out_idx += 2
          end
        when 6 # 2/2 (L, R, Ls, Rs)
          l = @block_pcm[0]
          r = @block_pcm[1]
          ls = @block_pcm[2]
          rs = @block_pcm[3]
          norm = 1.0 / (1.0 + slev)
          256.times do |i|
            output[out_idx] = ((l[i] + slev * ls[i]) * norm).to_f32
            output[out_idx + 1] = ((r[i] + slev * rs[i]) * norm).to_f32
            out_idx += 2
          end
        when 7 # 3/2 (L, C, R, Ls, Rs)
          l = @block_pcm[0]
          c = @block_pcm[1]
          r = @block_pcm[2]
          ls = @block_pcm[3]
          rs = @block_pcm[4]
          norm = 1.0 / (1.0 + clev + slev)
          256.times do |i|
            cv = clev * c[i]
            output[out_idx] = ((l[i] + cv + slev * ls[i]) * norm).to_f32
            output[out_idx + 1] = ((r[i] + cv + slev * rs[i]) * norm).to_f32
            out_idx += 2
          end
        end
      else
        # Native multichannel output in standard SMPTE/WAV/FFmpeg channel order
        ch_count = info.source_channels
        out_idx = base_sample * ch_count

        # Build channel order mapping from AC-3 bitstream indices -> SMPTE/WAV order
        order = StaticArray(Int32, 6).new(0)
        case acmod
        when 0, 2 # L, R (+ LFE)
          order[0] = 0; order[1] = 1
          order[2] = 2 if lfeon
        when 1 # C (+ LFE)
          order[0] = 0
          order[1] = 1 if lfeon
        when 3 # L, R, C (+ LFE)
          order[0] = 0; order[1] = 2; order[2] = 1
          order[3] = 3 if lfeon
        when 4 # L, R, S (+ LFE)
          order[0] = 0; order[1] = 1
          if lfeon
            order[2] = 3; order[3] = 2
          else
            order[2] = 2
          end
        when 5 # L, R, C, (LFE), S
          order[0] = 0; order[1] = 2; order[2] = 1
          if lfeon
            order[3] = 4; order[4] = 3
          else
            order[3] = 3
          end
        when 6 # L, R, (LFE), Ls, Rs
          order[0] = 0; order[1] = 1
          if lfeon
            order[2] = 4; order[3] = 2; order[4] = 3
          else
            order[2] = 2; order[3] = 3
          end
        when 7 # L, R, C, (LFE), Ls, Rs
          order[0] = 0; order[1] = 2; order[2] = 1
          if lfeon
            order[3] = 5; order[4] = 3; order[5] = 4
          else
            order[3] = 3; order[4] = 4
          end
        end

        256.times do |i|
          ch_count.times do |c_idx|
            output[out_idx] = @block_pcm[order[c_idx]][i].to_f32
            out_idx += 1
          end
        end
      end
    end
  end
end
