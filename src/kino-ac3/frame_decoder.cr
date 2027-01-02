module Kino::AC3
  # Parsed AC-3 / E-AC-3 SyncInfo + BSI frame header.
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

    # E-AC-3 (ATSC A/52 Annex E) fields
    getter? eac3 : Bool
    getter strmtyp : Int32
    getter substreamid : Int32
    getter num_blocks : Int32
    getter numblkscod : Int32
    getter chanmap : UInt16
    getter lorocmixlev : Float64
    getter lorosurmixlev : Float64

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
      @eac3 : Bool = false,
      @strmtyp : Int32 = 0,
      @substreamid : Int32 = 0,
      @num_blocks : Int32 = 6,
      @numblkscod : Int32 = 3,
      @chanmap : UInt16 = 0_u16,
      @lorocmixlev : Float64 = 0.7071067811865476,
      @lorosurmixlev : Float64 = 0.7071067811865476,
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

    # Shared parametric bit allocation engine (ATSC A/52 §7.2.2)
    @bit_alloc = BitAllocation.new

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

    # E-AC-3 frame-scoped state
    @eac3_expstre : Bool = true
    @eac3_ahte : Bool = false
    @eac3_snroffststr : Int32 = 0
    @eac3_transproce : Bool = false
    @eac3_blkswe : Bool = true
    @eac3_dithflage : Bool = true
    @eac3_bamode : Bool = true
    @eac3_frmfgaincode : Bool = true
    @eac3_dbaflde : Bool = true
    @eac3_skipflde : Bool = true
    @eac3_spxattene : Bool = false
    @eac3_cplinu = StaticArray(Bool, 6).new(false)
    @eac3_cplstre = StaticArray(Bool, 6).new(false)
    @eac3_cplexpstr = StaticArray(Int32, 6).new(EXP_REUSE)
    @eac3_chexpstr = Array(Array(Int32)).new(6) { Array(Int32).new(5, ::Kino::AC3::FrameDecoder::EXP_REUSE) }
    @eac3_lfeexpstr = StaticArray(Int32, 6).new(EXP_REUSE)
    @eac3_frmcsnroffst : Int32 = 0
    @eac3_frmfsnroffst : Int32 = 0
    @eac3_firstcplcos = StaticArray(Bool, 5).new(true)
    @eac3_firstcplleak : Bool = true
    @eac3_firstspxcos = StaticArray(Bool, 5).new(true)

    # E-AC-3 AHT state
    @eac3_cplahtinu : Bool = false
    @eac3_chahtinu = StaticArray(Bool, 5).new(false)
    @eac3_lfeahtinu : Bool = false
    @eac3_aht_cpl = Array(Array(Float64)).new(6) { Array(Float64).new(256, 0.0) }
    @eac3_aht_ch = Array(Array(Array(Float64))).new(6) { Array(Array(Float64)).new(6) { Array(Float64).new(256, 0.0) } }

    # E-AC-3 Spectral Extension (SPX) state
    @spxinu : Bool = false
    @spxbegf : Int32 = 0
    @chinspx = StaticArray(Bool, 5).new(false)
    @spx_copy_start_bin : Int32 = 0
    @spx_begin_bin : Int32 = 0
    @spx_end_bin : Int32 = 0
    @nspxsubnd : Int32 = 0
    @nspxbnds : Int32 = 0
    @spxbndstrc = StaticArray(Bool, 17).new(false)
    @spxbndsz = StaticArray(Int32, 17).new(0)
    @spxblnd = StaticArray(Float64, 5).new(0.0)
    @spxco = Array(Array(Float64)).new(5) { Array(Float64).new(17, 0.0) }
    @spx_noise_blend = StaticArray(Float64, 5).new(0.0)
    @spx_signal_blend = StaticArray(Float64, 5).new(0.0)

    # E-AC-3 Enhanced Coupling (ECPL) state (ETSI TS 102 366 / ATSC A/52 Annex E)
    @ecplinu : Bool = false
    @ecpl_begin_subbnd : Int32 = 0
    @ecpl_end_subbnd : Int32 = 0
    @necplbnd : Int32 = 0
    @ecplbndstrc = StaticArray(Bool, 22).new(false)
    @ecpl_bnd_start = StaticArray(Int32, 22).new(0)
    @ecpl_bnd_end = StaticArray(Int32, 22).new(0)
    @ecpl_firstchincpl : Int32 = -1
    @ecplangleintrp : Bool = false
    @ecplamp = Array(Array(Int32)).new(5) { Array(Int32).new(22, 0) }
    @ecplangle = Array(Array(Int32)).new(5) { Array(Int32).new(22, 0) }
    @ecplchaos = Array(Array(Int32)).new(5) { Array(Int32).new(22, 0) }
    @ecpltrans = StaticArray(Bool, 5).new(false)
    @ecpl_quad = Array(Float64).new(256, 0.0)

    # Last parsed frame info
    getter last_info : FrameInfo? = nil

    def reset : Nil
      @delay.each(&.fill(0.0))
      @lfsr = 0x0001_u16
      @last_info = nil
    end

    # Parses SyncInfo + BSI from the beginning of an AC-3 or E-AC-3 frame.
    def self.parse_header(data : Bytes) : FrameInfo
      if data.size < 7
        raise Error.new("AC-3 frame too short (#{data.size} bytes)")
      end

      if data[0] != 0x0B_u8 || data[1] != 0x77_u8
        raise Error.new("Invalid AC-3 sync word: 0x#{data[0].to_s(16)} 0x#{data[1].to_s(16)}")
      end

      bsid_peek = (data[5] >> 3).to_i32
      if bsid_peek > 10 && bsid_peek <= 16
        return parse_eac3_header(data)
      elsif bsid_peek > 16
        raise Error.new("Unsupported AC-3/E-AC-3 bitstream ID bsid=#{bsid_peek}")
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
      if bsid > 10
        raise Error.new("Unsupported AC-3 bitstream ID bsid=#{bsid} (expected 0..10)")
      end
      if bsid == 9
        sample_rate //= 2
      elsif bsid == 10
        sample_rate //= 4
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
        lorocmixlev: Tables::CMIXLEV[cmixlev],
        lorosurmixlev: Tables::SURMIXLEV[surmixlev],
      )
    end

    # Parses E-AC-3 (ATSC A/52 Annex E) SyncInfo + BSI.
    def self.parse_eac3_header(data : Bytes) : FrameInfo
      br = BitReader.new(data)
      br.skip_bits(16) # syncword 0x0B77

      strmtyp = br.read_bits(2)
      if strmtyp == 3
        raise Error.new("Invalid E-AC-3 strmtyp=3")
      end
      substreamid = br.read_bits(3)
      frmsiz = br.read_bits(11)
      frame_bytes = (frmsiz + 1) * 2

      fscod = br.read_bits(2)
      if fscod == 3
        fscod2 = br.read_bits(2)
        if fscod2 >= 3
          raise Error.new("Invalid E-AC-3 fscod2=#{fscod2}")
        end
        sample_rate = Tables::SAMPLE_RATES[fscod2] // 2
        eff_fscod = fscod2
        numblkscod = 3
      else
        numblkscod = br.read_bits(2)
        sample_rate = Tables::SAMPLE_RATES[fscod]
        eff_fscod = fscod
      end
      num_blocks = Tables::EAC3_NUM_BLOCKS[numblkscod]

      acmod = br.read_bits(3)
      lfeon = br.read_bool
      bsid = br.read_bits(5)
      if bsid <= 10 || bsid > 16
        raise Error.new("Invalid E-AC-3 bitstream ID bsid=#{bsid} (expected 11..16)")
      end

      dialnorm = br.read_bits(5)
      br.skip_bits(8) if br.read_bool # compre
      if acmod == 0
        br.skip_bits(5)                 # dialnorm2
        br.skip_bits(8) if br.read_bool # compr2e
      end

      chanmap = 0_u16
      if strmtyp == 1 && br.read_bool # chanmape
        chanmap = br.read_bits(16).to_u16
      end

      lorocmixlev = Tables::EAC3_MIXLEV[4]   # -3.0 dB default
      lorosurmixlev = Tables::EAC3_MIXLEV[4] # -3.0 dB default
      cmixlev = 0
      surmixlev = 0
      bsmod = 0
      dsurmod = 0

      if br.read_bool # mixmdate
        if acmod > 2
          br.skip_bits(2) # dmixmod
        end
        if (acmod & 1) != 0 && acmod > 2
          br.skip_bits(3) # ltrtcmixlev
          loro_c = br.read_bits(3)
          lorocmixlev = Tables::EAC3_MIXLEV[loro_c]
        end
        if (acmod & 4) != 0
          br.skip_bits(3) # ltrtsurmixlev
          loro_s = br.read_bits(3)
          lorosurmixlev = Tables::EAC3_MIXLEV[loro_s]
        end
        if lfeon && br.read_bool # lfemixlevcode
          br.skip_bits(5)        # lfemixlevcod
        end
        if strmtyp == 0
          br.skip_bits(6) if br.read_bool # pgmscle
          if acmod == 0
            br.skip_bits(6) if br.read_bool # pgmscl2e
          end
          br.skip_bits(6) if br.read_bool # extpgmscle
          mixdef = br.read_bits(2)
          case mixdef
          when 1
            br.skip_bits(5)
          when 2
            br.skip_bits(12)
          when 3
            mixdeflen = br.read_bits(5)
            br.skip_bits((mixdeflen + 2) * 8)
          end
          if acmod < 2
            br.skip_bits(14) if br.read_bool # paninfoe
            if acmod == 0
              br.skip_bits(14) if br.read_bool # paninfo2e
            end
          end
          if br.read_bool # frmmixcfginfoe
            if numblkscod == 0
              br.skip_bits(5)
            else
              num_blocks.times do
                br.skip_bits(5) if br.read_bool
              end
            end
          end
        end
      end

      if br.read_bool # infomdate
        bsmod = br.read_bits(3)
        br.skip_bits(2) # copyrightb + origbs
        if acmod == 2
          dsurmod = br.read_bits(2)
          br.skip_bits(2) # dheadphonmod
        end
        if acmod >= 6
          br.skip_bits(2) # dsurexmod
        end
        br.skip_bits(8) if br.read_bool # audprodie
        if acmod == 0
          br.skip_bits(8) if br.read_bool # audprodi2e
        end
        if fscod < 3
          br.skip_bits(1) # sourcefscod
        end
      end

      if strmtyp == 0 && numblkscod != 3
        br.skip_bits(1) # convsync
      end

      if strmtyp == 2
        blkid = (numblkscod == 3) ? 1 : br.read_bit
        if blkid == 1
          br.skip_bits(6) # frmsizecod
        end
      end

      if br.read_bool # addbsie
        addbsil = br.read_bits(6)
        br.skip_bits((addbsil + 1) * 8)
      end

      nfchans = Tables::NFCHANS[acmod]
      source_channels = nfchans + (lfeon ? 1 : 0)
      samples_in_frame = num_blocks * SAMPLES_PER_BLOCK
      bitrate = ((frame_bytes.to_i64 * 8 * sample_rate) // samples_in_frame).to_i32

      FrameInfo.new(
        sample_rate: sample_rate,
        fscod: eff_fscod,
        frmsizecod: frmsiz,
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
        eac3: true,
        strmtyp: strmtyp,
        substreamid: substreamid,
        num_blocks: num_blocks,
        numblkscod: numblkscod,
        chanmap: chanmap,
        lorocmixlev: lorocmixlev,
        lorosurmixlev: lorosurmixlev,
      )
    end

    # Decodes a single complete AC-3 or E-AC-3 frame into interleaved `Float32` samples.
    # AC-3 frames always yield 1536 PCM frames; E-AC-3 frames yield `num_blocks * 256` PCM frames.
    # When `downmix_stereo: true`, outputs 2 channels (Lo/Ro stereo downmix).
    # When `downmix_stereo: false`, outputs `source_channels` in standard SMPTE/WAV channel order.
    def decode_frame(data : Bytes, *, downmix_stereo : Bool = true) : Slice(Float32)
      info = FrameDecoder.parse_header(data)
      if data.size < info.frame_bytes
        raise Error.new("Truncated AC-3 frame: got #{data.size} bytes, expected #{info.frame_bytes}")
      end

      @last_info = info
      if info.eac3?
        return decode_eac3_frame(data, info, downmix_stereo: downmix_stereo)
      end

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

    private def decode_eac3_frame(data : Bytes, info : FrameInfo, *, downmix_stereo : Bool) : Slice(Float32)
      br = BitReader.new(data[0, info.frame_bytes])
      br.skip_bits(info.bsi_end_bit)

      out_channels = downmix_stereo ? 2 : info.source_channels
      total_samples = info.num_blocks * SAMPLES_PER_BLOCK
      output = Slice(Float32).new(total_samples * out_channels, 0.0_f32)

      # Reset frame-scoped state
      @blksw.fill(false)
      @dithflag.fill(true)
      @cplinu = false
      @phsflginu = false
      @chincpl.fill(false)
      @ecplinu = false
      @ecpl_begin_subbnd = 0
      @ecpl_end_subbnd = 0
      @necplbnd = 0
      @ecplbndstrc = Tables::EAC3_DEF_ECPL_BND_STRC
      @ecpl_firstchincpl = -1
      @ecplangleintrp = false
      @ecpltrans.fill(false)
      @spxinu = false
      @spxbegf = 0
      @chinspx.fill(false)
      @cpldeltbae = 2
      @deltbae.fill(2)
      @rematflg.fill(false)
      @eac3_firstcplcos.fill(true)
      @eac3_firstcplleak = true
      @eac3_firstspxcos.fill(true)
      @eac3_cplahtinu = false
      @eac3_chahtinu.fill(false)
      @eac3_lfeahtinu = false

      # Default bit allocation parameters (used when bamode == false)
      @sdecay = Tables::SLOW_DECAY[2]
      @fdecay = Tables::FAST_DECAY[1]
      @sgain = Tables::SLOW_GAIN[1]
      @dbknee = Tables::DB_PER_BIT[2]
      @floor = Tables::FLOOR_TAB[7]
      @cplfgain = Tables::FAST_GAIN[4]
      @fgain.fill(Tables::FAST_GAIN[4])
      @lfefgain = Tables::FAST_GAIN[4]

      decode_eac3_audfrm(br, info)

      info.num_blocks.times do |blk|
        decode_eac3_audio_block(br, info, blk)
        write_block_pcm(output, blk, info, downmix_stereo)
      end

      output
    end

    private def decode_eac3_audfrm(br : BitReader, info : FrameInfo) : Nil
      nfchans = info.nfchans
      acmod = info.acmod
      lfeon = info.lfeon
      num_blocks = info.num_blocks

      if info.numblkscod == 3
        @eac3_expstre = br.read_bool
        @eac3_ahte = br.read_bool
      else
        @eac3_expstre = true
        @eac3_ahte = false
      end

      @eac3_snroffststr = br.read_bits(2)
      @eac3_transproce = br.read_bool
      @eac3_blkswe = br.read_bool
      @eac3_dithflage = br.read_bool
      @eac3_bamode = br.read_bool
      @eac3_frmfgaincode = br.read_bool
      @eac3_dbaflde = br.read_bool
      @eac3_skipflde = br.read_bool
      @eac3_spxattene = br.read_bool

      # Coupling strategy flags across blocks
      if acmod > 1
        @eac3_cplstre[0] = true
        @eac3_cplinu[0] = br.read_bool
        blk = 1
        while blk < num_blocks
          @eac3_cplstre[blk] = br.read_bool
          if @eac3_cplstre[blk]
            @eac3_cplinu[blk] = br.read_bool
          else
            @eac3_cplinu[blk] = @eac3_cplinu[blk - 1]
          end
          blk += 1
        end
      else
        num_blocks.times do |blk|
          @eac3_cplstre[blk] = false
          @eac3_cplinu[blk] = false
        end
      end

      # Exponent strategy data (always in audfrm for E-AC-3)
      # When expstre == false (only possible when num_blocks == 6), 5-bit table-coded
      # strategies (EAC3_FRM_EXPSTR) are used for coupling and each fbw channel.
      # When expstre == true, explicit 2-bit per-block strategies are sent.
      if !@eac3_expstre
        any_cpl = false
        num_blocks.times { |blk| any_cpl = true if @eac3_cplinu[blk] }
        if any_cpl
          code = br.read_bits(5)
          6.times { |blk| @eac3_cplexpstr[blk] = @eac3_cplinu[blk] ? Tables::EAC3_FRM_EXPSTR[code][blk] : EXP_REUSE }
        else
          6.times { |blk| @eac3_cplexpstr[blk] = EXP_REUSE }
        end

        nfchans.times do |ch|
          code = br.read_bits(5)
          6.times { |blk| @eac3_chexpstr[blk][ch] = Tables::EAC3_FRM_EXPSTR[code][blk] }
        end

        if lfeon
          6.times { |blk| @eac3_lfeexpstr[blk] = br.read_bit }
        end
      else
        num_blocks.times do |blk|
          @eac3_cplexpstr[blk] = @eac3_cplinu[blk] ? br.read_bits(2) : EXP_REUSE
          nfchans.times do |ch|
            @eac3_chexpstr[blk][ch] = br.read_bits(2)
          end
        end

        if lfeon
          num_blocks.times do |blk|
            @eac3_lfeexpstr[blk] = br.read_bit
          end
        end
      end

      # Converter exponent strategy data
      if info.strmtyp == 0
        if num_blocks == 6 || br.read_bool # convexpstre
          nfchans.times { br.skip_bits(5) }
        end
      end

      # AHT (Adaptive Hybrid Transform) flags
      if @eac3_ahte
        # Coupling AHT eligibility: cplinu in all 6 blocks and exponents only in blk 0
        cpl_elig = @eac3_cplinu[0] && @eac3_cplexpstr[0] != EXP_REUSE
        if cpl_elig
          (1...6).each do |blk|
            if !@eac3_cplinu[blk] || @eac3_cplexpstr[blk] != EXP_REUSE
              cpl_elig = false
              break
            end
          end
        end
        @eac3_cplahtinu = cpl_elig ? br.read_bool : false

        nfchans.times do |ch|
          ch_elig = @eac3_chexpstr[0][ch] != EXP_REUSE
          if ch_elig
            (1...6).each do |blk|
              if @eac3_chexpstr[blk][ch] != EXP_REUSE
                ch_elig = false
                break
              end
            end
          end
          @eac3_chahtinu[ch] = ch_elig ? br.read_bool : false
        end

        if lfeon
          lfe_elig = @eac3_lfeexpstr[0] != EXP_REUSE
          if lfe_elig
            (1...6).each do |blk|
              if @eac3_lfeexpstr[blk] != EXP_REUSE
                lfe_elig = false
                break
              end
            end
          end
          @eac3_lfeahtinu = lfe_elig ? br.read_bool : false
        end
      end

      # Frame-level SNR offset
      if @eac3_snroffststr == 0
        @eac3_frmcsnroffst = br.read_bits(6)
        @eac3_frmfsnroffst = br.read_bits(4)
      end

      # Transient pre-noise processing
      if @eac3_transproce
        nfchans.times do
          if br.read_bool    # chintransproc
            br.skip_bits(18) # transprocloc (10) + transproclen (8)
          end
        end
      end

      # Spectral extension attenuation
      if @eac3_spxattene
        nfchans.times do
          if br.read_bool   # chinspxatten
            br.skip_bits(5) # spxattencod
          end
        end
      end

      # Block start information
      if info.numblkscod != 0
        if br.read_bool # blkstrtinfoe
          n = info.frame_bytes - 2
          log2_n = 0
          tmp = n
          while tmp > 1
            tmp >>= 1
            log2_n += 1
          end
          nblkstrtbits = (num_blocks - 1) * (4 + log2_n)
          br.skip_bits(nblkstrtbits)
        end
      end
    end

    private def decode_eac3_audio_block(br : BitReader, info : FrameInfo, blk : Int32) : Nil
      nfchans = info.nfchans
      acmod = info.acmod
      lfeon = info.lfeon
      fscod = info.fscod

      # 1. Block switch & dither flags
      if @eac3_blkswe
        nfchans.times { |ch| @blksw[ch] = br.read_bool }
      end
      if @eac3_dithflage
        nfchans.times { |ch| @dithflag[ch] = br.read_bool }
      end

      # 2. Dynamic range control
      if br.read_bool # dynrnge
        br.skip_bits(8)
      end
      if acmod == 0 && br.read_bool # dynrng2e
        br.skip_bits(8)
      end

      # 3. Spectral Extension (SPX) strategy & coordinates (A/52E §E.1.2.4)
      spxstre = (blk == 0) ? true : br.read_bool
      if spxstre
        @spxinu = br.read_bool
        if @spxinu
          if acmod == 1
            @chinspx[0] = true
          else
            nfchans.times { |ch| @chinspx[ch] = br.read_bool }
          end
          spxstrtf = br.read_bits(2)
          @spxbegf = br.read_bits(3)
          spxbegf = @spxbegf
          spxendf = br.read_bits(3)

          spx_beg_sub = spxbegf < 6 ? spxbegf + 2 : (spxbegf * 2) - 3
          spx_end_sub = spxendf < 3 ? spxendf + 5 : (spxendf * 2) + 3
          @spx_copy_start_bin = spxstrtf * 12 + 25
          @spx_begin_bin = spx_beg_sub * 12 + 25
          @spx_end_bin = spx_end_sub * 12 + 25
          @nspxsubnd = spx_end_sub - spx_beg_sub

          if br.read_bool # spxbndstrce
            @spxbndstrc[0] = false
            i = 1
            while i < @nspxsubnd && i < 17
              @spxbndstrc[i] = br.read_bool
              i += 1
            end
          else
            i = 0
            while i < @nspxsubnd && i < 17
              idx = spx_beg_sub + i
              @spxbndstrc[i] = idx < 17 ? Tables::EAC3_DEF_SPX_BND_STRC[idx] : true
              i += 1
            end
            @spxbndstrc[0] = false
          end

          # Compute SPX band sizes
          @nspxbnds = 1
          @spxbndsz[0] = 12
          i = 1
          while i < @nspxsubnd && i < 17
            if !@spxbndstrc[i]
              @spxbndsz[@nspxbnds] = 12
              @nspxbnds += 1
            else
              @spxbndsz[@nspxbnds - 1] += 12
            end
            i += 1
          end
        else
          @chinspx.fill(false)
          @eac3_firstspxcos.fill(true)
        end
      end

      if @spxinu
        nfchans.times do |ch|
          next unless @chinspx[ch]
          spxcoe = @eac3_firstspxcos[ch] ? true : br.read_bool
          @eac3_firstspxcos[ch] = false
          if spxcoe
            blnd = br.read_bits(5).to_f64 / 32.0
            @spxblnd[ch] = blnd
            @spx_noise_blend[ch] = Math.sqrt(3.0 * blnd)
            @spx_signal_blend[ch] = Math.sqrt(1.0 - blnd)
            mstrspxco = br.read_bits(2) * 3
            @nspxbnds.times do |bnd|
              spxcoexp = br.read_bits(4)
              spxcomant = br.read_bits(2)
              if spxcoexp == 15
                mant = spxcomant.to_f64
                exp = 14 + mstrspxco
              else
                mant = (spxcomant + 4).to_f64
                exp = spxcoexp + mstrspxco
              end
              @spxco[ch][bnd] = Math.ldexp(mant, -(exp + 2))
            end
          end
        end
      end

      # 4. Coupling strategy & coordinates (standard & enhanced coupling, ETSI TS 102 366 §E.1.2.4 / §E.3.3.2)
      @cplinu = @eac3_cplinu[blk]
      if @eac3_cplstre[blk]
        if @cplinu
          @ecplinu = br.read_bool
          if acmod == 2
            @chincpl[0] = true
            @chincpl[1] = true
          else
            nfchans.times { |ch| @chincpl[ch] = br.read_bool }
          end

          if !@ecplinu
            @phsflginu = (acmod == 2) ? br.read_bool : false
            @cplbegf = br.read_bits(4)
            if !@spxinu
              @cplendf = br.read_bits(4)
              @cplendmant = (@cplendf + 3) * 12 + 37
            else
              @cplendmant = @spx_begin_bin
              @cplendf = (@cplendmant - 37) // 12 - 3
            end
            @cplstrtmant = @cplbegf * 12 + 37
            @ncplsubnd = (@cplendmant - @cplstrtmant) // 12
            if @ncplsubnd < 1 || @ncplsubnd > 18
              raise Error.new("Invalid E-AC-3 coupling subband count: #{@ncplsubnd}")
            end

            if br.read_bool # cplbndstrce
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
              @cplbndstrc[0] = false
              @ncplbnd = 1
              i = 1
              while i < @ncplsubnd
                idx = @cplbegf + i
                flag = idx < 18 ? Tables::EAC3_DEF_CPL_BND_STRC[idx] : true
                @cplbndstrc[i] = flag
                @ncplbnd += 1 unless flag
                i += 1
              end
            end
          else
            # Enhanced coupling (ecplinu == 1, ATSC A/52 Annex E §E.1.2.4 / §E.3.3.2)
            @phsflginu = false
            ecplbegf = br.read_bits(4)
            @ecpl_begin_subbnd = if ecplbegf < 3
                                   ecplbegf * 2
                                 elsif ecplbegf < 13
                                   ecplbegf + 2
                                 else
                                   ecplbegf * 2 - 10
                                 end
            if !@spxinu
              ecplendf = br.read_bits(4)
              @ecpl_end_subbnd = ecplendf + 7
            else
              @ecpl_end_subbnd = @spxbegf < 6 ? @spxbegf + 5 : @spxbegf * 2
            end

            if @ecpl_begin_subbnd < 0 || @ecpl_end_subbnd > 22 || @ecpl_begin_subbnd >= @ecpl_end_subbnd
              raise Error.new("Invalid E-AC-3 enhanced coupling subband range: #{@ecpl_begin_subbnd}...#{@ecpl_end_subbnd}")
            end

            @cplstrtmant = Tables::EAC3_ECPL_SUBBND_TAB[@ecpl_begin_subbnd]
            @cplendmant = Tables::EAC3_ECPL_SUBBND_TAB[@ecpl_end_subbnd]

            if br.read_bool # ecplbndstrce
              start_sbnd = Math.max(9, @ecpl_begin_subbnd + 1)
              start_sbnd.times { |s| @ecplbndstrc[s] = false }
              sbnd = start_sbnd
              while sbnd < @ecpl_end_subbnd
                @ecplbndstrc[sbnd] = br.read_bool
                sbnd += 1
              end
            elsif blk == 0
              @ecplbndstrc = Tables::EAC3_DEF_ECPL_BND_STRC
            end

            # Build enhanced coupling band bin boundaries [start, end)
            @necplbnd = 0
            sbnd = @ecpl_begin_subbnd
            while sbnd < @ecpl_end_subbnd
              bin_start = Tables::EAC3_ECPL_SUBBND_TAB[sbnd]
              bin_end = Tables::EAC3_ECPL_SUBBND_TAB[sbnd + 1]
              if sbnd == @ecpl_begin_subbnd || sbnd < 9 || !@ecplbndstrc[sbnd]
                @ecpl_bnd_start[@necplbnd] = bin_start
                @ecpl_bnd_end[@necplbnd] = bin_end
                @necplbnd += 1
              else
                @ecpl_bnd_end[@necplbnd - 1] = bin_end
              end
              sbnd += 1
            end
          end
        else
          @ecplinu = false
          @chincpl.fill(false)
          @eac3_firstcplcos.fill(true)
          @eac3_firstcplleak = true
          @phsflginu = false
        end
      end

      if @cplinu
        if !@ecplinu
          cplcoe_any = false
          nfchans.times do |ch|
            next unless @chincpl[ch]
            cplcoe = @eac3_firstcplcos[ch] ? true : br.read_bool
            @eac3_firstcplcos[ch] = false
            if cplcoe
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
            @ncplbnd.times { |bnd| @phsflg[bnd] = br.read_bool }
          end
        else
          # Enhanced coupling coordinates (ETSI TS 102 366 §E.1.2.4)
          @ecpl_firstchincpl = -1
          @ecplangleintrp = br.read_bool
          nfchans.times do |ch|
            next unless @chincpl[ch]
            @ecpl_firstchincpl = ch if @ecpl_firstchincpl == -1
            if @eac3_firstcplcos[ch]
              ecplparam1e = true
              ecplparam2e = ch > @ecpl_firstchincpl
              @eac3_firstcplcos[ch] = false
            else
              ecplparam1e = br.read_bool
              ecplparam2e = ch > @ecpl_firstchincpl ? br.read_bool : false
            end

            if ecplparam1e
              @necplbnd.times { |bnd| @ecplamp[ch][bnd] = br.read_bits(5) }
            end
            if ecplparam2e
              @necplbnd.times do |bnd|
                @ecplangle[ch][bnd] = br.read_bits(6)
                @ecplchaos[ch][bnd] = br.read_bits(3)
              end
            end
            if ch > @ecpl_firstchincpl
              @ecpltrans[ch] = br.read_bool
            else
              @ecpltrans[ch] = false
            end
          end
        end
      end

      # 5. Rematrixing (stereo only)
      if acmod == 2
        rematstr = (blk == 0) ? true : br.read_bool
        if rematstr
          end_bin = if @cplinu
                      @cplstrtmant
                    elsif @spxinu
                      @spx_begin_bin
                    else
                      253
                    end
          @nrematbnds = 4
          4.times do |b|
            if Tables::REMAT_BANDS[b][0] >= end_bin
              @nrematbnds = b
              break
            end
          end
          @nrematbnds.times { |bnd| @rematflg[bnd] = br.read_bool }
        end
      end

      # 6. Exponent strategies (always decoded in audfrm for E-AC-3)
      cplexpstr = @eac3_cplexpstr[blk]
      chexpstr = StaticArray(Int32, 5).new(EXP_REUSE)
      nfchans.times { |ch| chexpstr[ch] = @eac3_chexpstr[blk][ch] }
      lfeexpstr = lfeon ? @eac3_lfeexpstr[blk] : EXP_REUSE

      nfchans.times do |ch|
        if chexpstr[ch] != EXP_REUSE
          if @chincpl[ch]
            @endmant[ch] = @cplstrtmant
          elsif @chinspx[ch]
            @endmant[ch] = @spx_begin_bin
          else
            chbwcod = br.read_bits(6)
            if chbwcod > 60
              raise Error.new("Invalid E-AC-3 chbwcod=#{chbwcod}")
            end
            @endmant[ch] = ((chbwcod + 12) * 3) + 37
          end
        elsif @chincpl[ch]
          @endmant[ch] = @cplstrtmant
        elsif @chinspx[ch]
          @endmant[ch] = @spx_begin_bin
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

      # 8. Bit allocation parametric info
      if @eac3_bamode
        if br.read_bool # baie
          @sdecay = Tables::SLOW_DECAY[br.read_bits(2)]
          @fdecay = Tables::FAST_DECAY[br.read_bits(2)]
          @sgain = Tables::SLOW_GAIN[br.read_bits(2)]
          @dbknee = Tables::DB_PER_BIT[br.read_bits(2)]
          @floor = Tables::FLOOR_TAB[br.read_bits(3)]
        end
      end

      case @eac3_snroffststr
      when 0
        @csnroffst = @eac3_frmcsnroffst
        @cplfsnroffst = @eac3_frmfsnroffst
        @fsnroffst.fill(@eac3_frmfsnroffst)
        @lfefsnroffst = @eac3_frmfsnroffst
      when 1
        if blk == 0
          @csnroffst = br.read_bits(6)
          @cplfsnroffst = br.read_bits(4) if @cplinu
          nfchans.times { |ch| @fsnroffst[ch] = br.read_bits(4) }
          @lfefsnroffst = br.read_bits(4) if lfeon
        end
      when 2
        if blk == 0 || br.read_bool # snroffste
          @csnroffst = br.read_bits(6)
          @cplfsnroffst = br.read_bits(4) if @cplinu
          nfchans.times { |ch| @fsnroffst[ch] = br.read_bits(4) }
          @lfefsnroffst = br.read_bits(4) if lfeon
        end
      end

      if @eac3_frmfgaincode
        fgaincode = (blk == 0) ? true : br.read_bool
        if fgaincode
          @cplfgain = Tables::FAST_GAIN[br.read_bits(3)] if @cplinu
          nfchans.times { |ch| @fgain[ch] = Tables::FAST_GAIN[br.read_bits(3)] }
          @lfefgain = Tables::FAST_GAIN[br.read_bits(3)] if lfeon
        end
      end

      if info.strmtyp == 0
        if br.read_bool # convsnroffste
          br.skip_bits(10)
        end
      end

      if @cplinu
        cplleake = @eac3_firstcplleak ? true : br.read_bool
        @eac3_firstcplleak = false
        if cplleake
          @cplfleak = br.read_bits(3)
          @cplsleak = br.read_bits(3)
        end
      end

      if @eac3_dbaflde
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
      end

      # 9. Skip dummy data
      if @eac3_skipflde
        if br.read_bool # skiple
          skipl = br.read_bits(9)
          br.skip_bits(skipl * 8)
        end
      end

      # 10. Parametric bit allocation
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

      # 11. Decode quantized mantissas (standard or AHT)
      @q3_cnt = 0
      @q5_cnt = 0
      @q11_cnt = 0
      got_cplchan = false

      nfchans.times do |ch|
        c = @coeffs[ch]
        c.fill(0.0)
        if @eac3_chahtinu[ch]
          if blk == 0
            decode_aht_mantissas(br, 0, @endmant[ch], @exps[ch], @bap[ch], @eac3_aht_ch[ch])
          end
          @endmant[ch].times { |b| c[b] = @eac3_aht_ch[ch][blk][b] }
        else
          decode_mantissas(br, 0, @endmant[ch], @exps[ch], @bap[ch], c, @dithflag[ch])
        end

        if @cplinu && @chincpl[ch] && !got_cplchan
          @cpl_coeffs.fill(0.0)
          if @eac3_cplahtinu
            if blk == 0
              decode_aht_mantissas(br, @cplstrtmant, @cplendmant, @cplexps, @cplbap, @eac3_aht_cpl)
            end
            (@cplstrtmant...@cplendmant).each { |b| @cpl_coeffs[b] = @eac3_aht_cpl[blk][b] }
          else
            decode_mantissas(br, @cplstrtmant, @cplendmant, @cplexps, @cplbap, @cpl_coeffs, false)
          end
          got_cplchan = true
        end
      end

      if lfeon
        lfe_c = @coeffs[nfchans]
        lfe_c.fill(0.0)
        if @eac3_lfeahtinu
          if blk == 0
            decode_aht_mantissas(br, 0, 7, @exps[nfchans], @bap[nfchans], @eac3_aht_ch[nfchans])
          end
          7.times { |b| lfe_c[b] = @eac3_aht_ch[nfchans][blk][b] }
        else
          decode_mantissas(br, 0, 7, @exps[nfchans], @bap[nfchans], lfe_c, false)
        end
      end

      # 12. Uncouple coupling channel into coupled channels
      if @cplinu
        if !@ecplinu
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
        else
          apply_ecpl(nfchans)
        end
      end

      # 13. Spectral Extension (SPX) synthesis (A/52E §E.3.2)
      if @spxinu
        apply_spx(nfchans)
      end

      # 14. Stereo rematrixing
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

      # 15. IMDCT + KBD window + overlap-add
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

    # E-AC-3 Enhanced Coupling (ECPL) synthesis (ETSI TS 102 366 §E.3.3.2 / §E.3.3.14):
    # Reconstructs coupled channel spectral coefficients from the coupling channel using
    # per-band amplitude scaling, quadrature (MDST) phase rotation, optional linear angle
    # interpolation across band centers (`ecplangleintrp`), chaos phase decorrelation, and
    # transient amplitude compensation (`ecpltrans`).
    private def apply_ecpl(nfchans : Int32) : Nil
      # Compute single-block KBD-windowed quadrature (MDST) approximation of @cpl_coeffs
      # over [@cplstrtmant...@cplendmant] using the exact antisymmetric KBD inner-product kernel.
      c1 = 0.591385
      c3 = 0.107905
      b = @cplstrtmant
      while b < @cplendmant
        xm1 = (b - 1 >= @cplstrtmant) ? @cpl_coeffs[b - 1] : 0.0
        xp1 = (b + 1 < @cplendmant) ? @cpl_coeffs[b + 1] : 0.0
        xm3 = (b - 3 >= @cplstrtmant) ? @cpl_coeffs[b - 3] : 0.0
        xp3 = (b + 3 < @cplendmant) ? @cpl_coeffs[b + 3] : 0.0
        @ecpl_quad[b] = c1 * (xp1 - xm1) + c3 * (xp3 - xm3)
        b += 1
      end

      nfchans.times do |ch|
        next unless @chincpl[ch]
        c = @coeffs[ch]
        dith = @dithflag[ch]
        is_ref = (ch == @ecpl_firstchincpl)
        trans = @ecpltrans[ch]

        @necplbnd.times do |bnd|
          b_start = @ecpl_bnd_start[bnd]
          b_end = @ecpl_bnd_end[bnd]
          amp = Tables::EAC3_ECPL_AMP_TAB[@ecplamp[ch][bnd]]

          if is_ref
            bin = b_start
            while bin < b_end
              re = (@cplbap[bin] == 0 && dith) ? (next_dither * Tables::EXP_SCALE[@cplexps[bin]]) : @cpl_coeffs[bin]
              c[bin] = re * amp
              bin += 1
            end
          else
            chaos = Tables::EAC3_ECPL_CHAOS_TAB[@ecplchaos[ch][bnd]]
            amp_eff = trans ? amp : (amp * (1.0 + 0.38 * chaos))
            ang_curr = Tables::EAC3_ECPL_ANGLE_TAB[@ecplangle[ch][bnd]] * Math::PI
            center_curr = 0.5 * (b_start + b_end - 1)

            bin = b_start
            while bin < b_end
              theta = ang_curr
              if @ecplangleintrp && @necplbnd > 1
                if bin < center_curr && bnd > 0
                  prev_center = 0.5 * (@ecpl_bnd_start[bnd - 1] + @ecpl_bnd_end[bnd - 1] - 1)
                  ang_prev = Tables::EAC3_ECPL_ANGLE_TAB[@ecplangle[ch][bnd - 1]] * Math::PI
                  diff = ang_curr - ang_prev
                  diff -= 2.0 * Math::PI if diff > Math::PI
                  diff += 2.0 * Math::PI if diff < -Math::PI
                  t = (bin - prev_center) / (center_curr - prev_center)
                  theta = ang_prev + diff * t
                elsif bin > center_curr && bnd + 1 < @necplbnd
                  next_center = 0.5 * (@ecpl_bnd_start[bnd + 1] + @ecpl_bnd_end[bnd + 1] - 1)
                  ang_next = Tables::EAC3_ECPL_ANGLE_TAB[@ecplangle[ch][bnd + 1]] * Math::PI
                  diff = ang_next - ang_curr
                  diff -= 2.0 * Math::PI if diff > Math::PI
                  diff += 2.0 * Math::PI if diff < -Math::PI
                  t = (bin - center_curr) / (next_center - center_curr)
                  theta = ang_curr + diff * t
                end
              end

              if chaos != 0.0 && !trans
                # LFSR unit-range pseudo-random phase jitter scaled by chaos (-1..0)
                u = next_dither * 1.4142135623730951
                theta += chaos * Math::PI * u
              end

              if @cplbap[bin] == 0 && dith
                re = next_dither * Tables::EXP_SCALE[@cplexps[bin]]
                c[bin] = re * amp_eff
              else
                re = @cpl_coeffs[bin]
                im = @ecpl_quad[bin]
                c[bin] = amp_eff * (re * Math.cos(theta) - im * Math.sin(theta))
              end
              bin += 1
            end
          end
        end
      end
    end

    # E-AC-3 Spectral Extension (SPX) synthesis: replicates lower-band spectral
    # coefficients into the SPX range, blends with LFSR noise, normalizes per-band
    # RMS energy, and scales by the decoded SPX coordinates.
    private def apply_spx(nfchans : Int32) : Nil
      nfchans.times do |ch|
        next unless @chinspx[ch]
        c = @coeffs[ch]
        copy_len = @spx_begin_bin - @spx_copy_start_bin
        next if copy_len <= 0

        # Copy lower-band bins into SPX range
        dst_bin = @spx_begin_bin
        src_off = 0
        while dst_bin < @spx_end_bin && dst_bin < 256
          c[dst_bin] = c[@spx_copy_start_bin + src_off]
          src_off += 1
          src_off = 0 if src_off >= copy_len
          dst_bin += 1
        end

        # Normalize each SPX band and blend with noise
        sig_blend = @spx_signal_blend[ch]
        noi_blend = @spx_noise_blend[ch]
        bin = @spx_begin_bin
        @nspxbnds.times do |bnd|
          sz = @spxbndsz[bnd]
          stop = bin + sz
          stop = 256 if stop > 256
          count = stop - bin
          break if count <= 0

          rms_sum = 0.0
          i = bin
          while i < stop
            rms_sum += c[i] * c[i]
            i += 1
          end
          rms = Math.sqrt(rms_sum / count)
          inv_rms = rms > 1e-12 ? (1.0 / rms) : 0.0
          coord = @spxco[ch][bnd]

          i = bin
          while i < stop
            sig = c[i] * inv_rms * sig_blend
            noi = next_dither * noi_blend
            c[i] = (sig + noi) * coord
            i += 1
          end
          bin = stop
        end
      end
    end

    # E-AC-3 Adaptive Hybrid Transform (AHT) 6-block GAQ/IDCT-II mantissa decoder.
    private def decode_aht_mantissas(
      br : BitReader,
      start : Int32,
      stop : Int32,
      exps : Array(Int32),
      bap : Array(Int32),
      dst_blocks : Array(Array(Float64)),
    ) : Nil
      gaq_mode = br.read_bits(2)
      gaq_gains = Array(Int32).new(256, 0)
      gaq_count = 0

      if gaq_mode == 1 || gaq_mode == 2
        # Pre-mantissa GAQ gain codes
        bin = start
        while bin < stop
          if bap[bin] > 7 && bap[bin] < 18
            gaq_gains[gaq_count] = br.read_bits(gaq_mode == 1 ? 1 : 2)
            gaq_count += 1
          end
          bin += 1
        end
      end

      # 6-point IDCT-II cosine basis for AHT (A/52E §E.3.3)
      bin = start
      while bin < stop
        b = bap[bin]
        scale = Tables::EXP_SCALE[exps[bin]]
        mants = StaticArray(Float64, 6).new(0.0)

        if b == 0
          6.times { |k| mants[k] = 0.0 }
        elsif b <= 5
          bits = b + 1
          6.times do |k|
            v = br.read_signed_bits(bits)
            mants[k] = Math.ldexp(v.to_f64, -(bits - 1))
          end
        else
          bits = Tables::ASYM_BITS[b < 16 ? b : 15]
          6.times do |k|
            v = br.read_signed_bits(bits)
            mants[k] = Math.ldexp(v.to_f64, -(bits - 1))
          end
        end

        # Inverse 6-point DCT-II across the 6 audio blocks
        6.times do |blk|
          sum = 0.0
          6.times do |k|
            c_val = Math.cos(Math::PI * k * (2 * blk + 1) / 12.0)
            w = k == 0 ? 1.0 : Math.sqrt(2.0)
            sum += w * mants[k] * c_val
          end
          dst_blocks[blk][bin] = (sum / 6.0) * scale
        end

        bin += 1
      end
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

    # ATSC A/52 §7.2.2 parametric bit allocation (delegated to shared BitAllocation).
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
      @bit_alloc.compute_bap(
        start: start,
        stop: stop,
        exps: exps,
        bap: bap,
        fscod: fscod,
        sdecay: @sdecay,
        fdecay: @fdecay,
        sgain: @sgain,
        dbknee: @dbknee,
        floor: @floor,
        fgain: fgain,
        csnroffst: @csnroffst,
        fsnroffst: fsnroffst,
        cplfleak: @cplfleak,
        cplsleak: @cplsleak,
        deltbae: deltbae,
        deltnseg: deltnseg,
        deltoffst: deltoffst,
        deltlen: deltlen,
        deltba: deltba,
      )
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
        clev = info.lorocmixlev
        slev = info.lorosurmixlev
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
