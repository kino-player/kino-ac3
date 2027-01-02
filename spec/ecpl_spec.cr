require "./spec_helper"

# Helper that synthesizes a spec-compliant E-AC-3 (bsid=16, ETSI TS 102 366 Annex E)
# syncframe using Enhanced Coupling (`ecplinu = 1`) for deterministic unit testing of
# amplitude scaling, phase rotation, angle interpolation, chaos/transient handling,
# custom/default banding structures, multi-block reuse, 5.1 channels, and SPX interaction.
private def build_eac3_ecpl_frame(
  *,
  acmod : Int32 = 2,
  lfeon : Bool = false,
  numblkscod : Int32 = 3, # 3 => 6 blocks
  ecplbegf : Int32 = 4,   # ecpl_begin_subbnd = 6 (bin 61)
  ecplendf : Int32 = 6,   # ecpl_end_subbnd = 13 (bin 145)
  chincpl : Array(Bool)? = nil,
  ecplbndstrce : Bool = false,
  ecplbndstrc : Array(Bool)? = nil,
  ecplangleintrp : Bool = false,
  amps : Array(Array(Int32))? = nil,   # [ch][bnd] 5-bit ecplamp
  angles : Array(Array(Int32))? = nil, # [ch][bnd] 6-bit ecplangle
  chaos : Array(Array(Int32))? = nil,  # [ch][bnd] 3-bit ecplchaos
  trans : Array(Bool)? = nil,          # [ch] 1-bit ecpltrans
  reuse_params_after_blk0 : Bool = true,
  cpl_bin : Int32 = 75,     # bin inside ecpl range to excite with a pure tone
  cpl_mant : Int32 = 16384, # 16-bit signed mantissa (0.5 at exp=0)
  spxinu : Bool = false,
  spxbegf : Int32 = 4, # spx_begin_bin = (4+2)*12 + 25 = 97 -> ecpl_end_subbnd = 9 (bin 97)
) : Bytes
  nfchans = Kino::AC3::Tables::NFCHANS[acmod]
  num_blocks = Kino::AC3::Tables::EAC3_NUM_BLOCKS[numblkscod]
  frame_bytes = 4096
  frmsiz = frame_bytes // 2 - 1

  ch_coupled = chincpl || Array(Bool).new(nfchans, true)

  # Compute enhanced coupling subband & band geometry matching ATSC A/52 Annex E
  ecpl_begin_subbnd = if ecplbegf < 3
                        ecplbegf * 2
                      elsif ecplbegf < 13
                        ecplbegf + 2
                      else
                        ecplbegf * 2 - 10
                      end
  ecpl_end_subbnd = if !spxinu
                      ecplendf + 7
                    else
                      spxbegf < 6 ? spxbegf + 5 : spxbegf * 2
                    end

  cplstrtmant = Kino::AC3::Tables::EAC3_ECPL_SUBBND_TAB[ecpl_begin_subbnd]
  cplendmant = Kino::AC3::Tables::EAC3_ECPL_SUBBND_TAB[ecpl_end_subbnd]

  bnd_strc = Kino::AC3::Tables::EAC3_DEF_ECPL_BND_STRC
  if ecplbndstrce && ecplbndstrc
    start_sbnd = Math.max(9, ecpl_begin_subbnd + 1)
    start_sbnd.times { |s| bnd_strc[s] = false }
    (start_sbnd...ecpl_end_subbnd).each_with_index do |sbnd, idx|
      bnd_strc[sbnd] = idx < ecplbndstrc.size ? ecplbndstrc[idx] : false
    end
  end

  necplbnd = 0
  sbnd = ecpl_begin_subbnd
  while sbnd < ecpl_end_subbnd
    if sbnd == ecpl_begin_subbnd || sbnd < 9 || !bnd_strc[sbnd]
      necplbnd += 1
    end
    sbnd += 1
  end

  # Precompute exact BAP for flat zero exponents (all exp = 0 -> psd = 3072) at high SNR
  bit_alloc = Kino::AC3::BitAllocation.new
  sdecay = Kino::AC3::Tables::SLOW_DECAY[2]
  fdecay = Kino::AC3::Tables::FAST_DECAY[1]
  sgain = Kino::AC3::Tables::SLOW_GAIN[1]
  dbknee = Kino::AC3::Tables::DB_PER_BIT[2]
  floor = Kino::AC3::Tables::FLOOR_TAB[7]
  fgain = Kino::AC3::Tables::FAST_GAIN[4]
  csnroffst = 63
  fsnroffst = 15

  ch_exps = Array(Int32).new(256, 2)
  cpl_exps = Array(Int32).new(256, 2)
  ch_bap = Array(Int32).new(256, 0)
  cpl_bap = Array(Int32).new(256, 0)
  lfe_bap = Array(Int32).new(256, 0)

  bit_alloc.compute_bap(
    start: cplstrtmant,
    stop: cplendmant,
    exps: cpl_exps,
    bap: cpl_bap,
    fscod: 0,
    sdecay: sdecay,
    fdecay: fdecay,
    sgain: sgain,
    dbknee: dbknee,
    floor: floor,
    fgain: fgain,
    csnroffst: csnroffst,
    fsnroffst: fsnroffst,
    cplfleak: 0,
    cplsleak: 0,
  )
  bit_alloc.compute_bap(
    start: 0,
    stop: cplstrtmant,
    exps: ch_exps,
    bap: ch_bap,
    fscod: 0,
    sdecay: sdecay,
    fdecay: fdecay,
    sgain: sgain,
    dbknee: dbknee,
    floor: floor,
    fgain: fgain,
    csnroffst: csnroffst,
    fsnroffst: fsnroffst,
  )
  if lfeon
    bit_alloc.compute_bap(
      start: 0,
      stop: 7,
      exps: ch_exps,
      bap: lfe_bap,
      fscod: 0,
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

  # Also uncoupled channel BAP (if any channel is not coupled, chbwcod = 0 => endmant = 73)
  uncpl_endmant = 73
  uncpl_bap = Array(Int32).new(256, 0)
  bit_alloc.compute_bap(
    start: 0,
    stop: uncpl_endmant,
    exps: ch_exps,
    bap: uncpl_bap,
    fscod: 0,
    sdecay: sdecay,
    fdecay: fdecay,
    sgain: sgain,
    dbknee: dbknee,
    floor: floor,
    fgain: fgain,
    csnroffst: csnroffst,
    fsnroffst: fsnroffst,
  )

  frame = Bytes.new(frame_bytes, 0_u8)
  bw = Kino::AC3::BitWriter.new(frame)

  # --- E-AC-3 SyncInfo + BSI ---
  bw.write_bits(0x0B77, 16) # syncword
  bw.write_bits(0, 2)       # strmtyp = 0 (independent)
  bw.write_bits(0, 3)       # substreamid = 0
  bw.write_bits(frmsiz, 11)
  bw.write_bits(0, 2) # fscod = 0 (48 kHz)
  bw.write_bits(numblkscod, 2)
  bw.write_bits(acmod, 3)
  bw.write_bool(lfeon)
  bw.write_bits(16, 5)                    # bsid = 16 (E-AC-3)
  bw.write_bits(31, 5)                    # dialnorm
  bw.write_bool(false)                    # compre
  bw.write_bool(false)                    # mixmdate
  bw.write_bool(false)                    # infomdate
  bw.write_bool(false) if numblkscod != 3 # convsync
  bw.write_bool(false)                    # addbsie

  # --- audfrm ---
  if numblkscod == 3
    bw.write_bool(true)  # expstre = true (explicit 2-bit per-block strategies)
    bw.write_bool(false) # ahte = false
  end
  bw.write_bits(0, 2)  # snroffststr = 0 (frame-level SNR offset)
  bw.write_bool(false) # transproce
  bw.write_bool(false) # blkswe (all long blocks)
  bw.write_bool(false) # dithflage (dithflag stays default true)
  bw.write_bool(false) # bamode (use defaults)
  bw.write_bool(false) # frmfgaincode (use defaults)
  bw.write_bool(false) # dbaflde
  bw.write_bool(false) # skipflde
  bw.write_bool(false) # spxattene

  # Coupling strategy flags across blocks
  bw.write_bool(true) # cplinu[0] = true
  (1...num_blocks).each do
    bw.write_bool(false) # cplstre[blk] = false (reuse coupling strategy)
  end

  # Explicit per-block exponent strategies: blk 0 = D15, blk 1.. = REUSE
  num_blocks.times do |blk|
    bw.write_bits(blk == 0 ? 1 : 0, 2) # cplexpstr
    nfchans.times { bw.write_bits(blk == 0 ? 1 : 0, 2) }
  end
  if lfeon
    num_blocks.times { |blk| bw.write_bit(blk == 0 ? 1 : 0) }
  end

  # Converter exponent strategy data (strmtyp == 0)
  if num_blocks == 6
    nfchans.times { bw.write_bits(0, 5) }
  else
    bw.write_bool(false) # convexpstre = false
  end

  # Frame-level SNR offset (snroffststr == 0)
  bw.write_bits(csnroffst, 6)
  bw.write_bits(fsnroffst, 4)

  # Block start info
  bw.write_bool(false) if numblkscod != 0 # blkstrtinfoe = false

  # --- Audio blocks ---
  num_blocks.times do |blk|
    bw.write_bool(false) # dynrnge = 0

    # SPX strategy & coordinates
    if blk == 0
      bw.write_bool(spxinu)
      if spxinu
        nfchans.times { bw.write_bool(true) } # chinspx
        bw.write_bits(0, 2)                   # spxstrtf = 0 (bin 25)
        bw.write_bits(spxbegf, 3)
        bw.write_bits(3, 3)  # spxendf = 3 -> spx_end_sub = 9 -> bin 133
        bw.write_bool(false) # spxbndstrce = false (default)
      end
    else
      bw.write_bool(false) # spxstre = false
    end

    if spxinu
      spx_beg_sub = spxbegf < 6 ? spxbegf + 2 : (spxbegf * 2) - 3
      spx_end_sub = 9
      nspxsubnd = spx_end_sub - spx_beg_sub
      nspxbnds = 1
      i = 1
      while i < nspxsubnd && i < 17
        idx = spx_beg_sub + i
        flag = idx < 17 ? Kino::AC3::Tables::EAC3_DEF_SPX_BND_STRC[idx] : true
        nspxbnds += 1 unless flag
        i += 1
      end
      nfchans.times do
        if blk == 0
          bw.write_bits(0, 5) # spxblnd = 0
          bw.write_bits(0, 2) # mstrspxco = 0
          nspxbnds.times do
            bw.write_bits(15, 4) # spxcoexp = 15
            bw.write_bits(0, 2)  # spxcomant = 0 (zero SPX gain)
          end
        else
          bw.write_bool(false) # spxcoe = false
        end
      end
    end

    # Coupling strategy (blk 0 only since cplstre[1..] == false)
    if blk == 0
      bw.write_bool(true) # ecplinu = 1 !!
      unless acmod == 2
        nfchans.times { |ch| bw.write_bool(ch_coupled[ch]) }
      end
      bw.write_bits(ecplbegf, 4)
      bw.write_bits(ecplendf, 4) unless spxinu
      bw.write_bool(ecplbndstrce)
      if ecplbndstrce
        start_sbnd = Math.max(9, ecpl_begin_subbnd + 1)
        (start_sbnd...ecpl_end_subbnd).each do |s|
          bw.write_bool(bnd_strc[s])
        end
      end
    end

    # Enhanced coupling coordinates
    bw.write_bool(ecplangleintrp)
    firstchincpl = -1
    nfchans.times do |ch|
      next unless ch_coupled[ch]
      firstchincpl = ch if firstchincpl == -1
      if blk == 0
        p1 = true
        p2 = ch > firstchincpl
      else
        p1 = !reuse_params_after_blk0
        bw.write_bool(p1)
        if ch > firstchincpl
          p2 = !reuse_params_after_blk0
          bw.write_bool(p2)
        else
          p2 = false
        end
      end

      if p1
        necplbnd.times do |bnd|
          amp_val = amps && ch < amps.size && bnd < amps[ch].size ? amps[ch][bnd] : 0
          bw.write_bits(amp_val, 5)
        end
      end
      if p2
        necplbnd.times do |bnd|
          ang_val = angles && ch < angles.size && bnd < angles[ch].size ? angles[ch][bnd] : 0
          ch_val = chaos && ch < chaos.size && bnd < chaos[ch].size ? chaos[ch][bnd] : 0
          bw.write_bits(ang_val, 6)
          bw.write_bits(ch_val, 3)
        end
      end
      if ch > firstchincpl
        tr_val = trans && ch < trans.size ? trans[ch] : false
        bw.write_bool(tr_val)
      end
    end

    # Stereo rematrixing
    if acmod == 2
      if blk == 0
        nremat = 4
        4.times do |b|
          if Kino::AC3::Tables::REMAT_BANDS[b][0] >= cplstrtmant
            nremat = b
            break
          end
        end
        nremat.times { bw.write_bool(false) }
      else
        bw.write_bool(false) # rematstr = false
      end
    end

    # Bandwidth code for uncoupled channels in blk 0
    if blk == 0
      nfchans.times do |ch|
        bw.write_bits(0, 6) unless ch_coupled[ch] # chbwcod = 0 => endmant = 73
      end
    end

    # Exponents (blk 0 only, D15, flat exp = 2 via diff = 0 -> code 62)
    if blk == 0
      ncplgrps = (cplendmant - cplstrtmant) // 3
      bw.write_bits(1, 4) # absexp << 1 == 2
      ncplgrps.times { bw.write_bits(62, 7) }

      nfchans.times do |ch|
        em = ch_coupled[ch] ? cplstrtmant : uncpl_endmant
        nchgrps = (em + 3 - 4) // 3
        bw.write_bits(2, 4) # absexp = 2
        nchgrps.times { bw.write_bits(62, 7) }
        bw.write_bits(0, 2) # gainrng
      end

      if lfeon
        bw.write_bits(2, 4)
        2.times { bw.write_bits(62, 7) }
      end
    end

    # convsnroffste (strmtyp == 0)
    bw.write_bool(false)

    # cplleake (blk 0 is firstcplleak -> implicit true)
    if blk == 0
      bw.write_bits(0, 3) # cplfleak
      bw.write_bits(0, 3) # cplsleak
    else
      bw.write_bool(false) # cplleake = false
    end

    # Mantissas (all bins have bap = 15 -> 16-bit signed because exp = 2 & snr = max!)
    got_cpl = false
    nfchans.times do |ch|
      em = ch_coupled[ch] ? cplstrtmant : uncpl_endmant
      bap_arr = ch_coupled[ch] ? ch_bap : uncpl_bap
      em.times do |b|
        bits = Kino::AC3::Tables::ASYM_BITS[bap_arr[b]]
        bw.write_bits(0, bits) if bits > 0
      end

      if ch_coupled[ch] && !got_cpl
        (cplstrtmant...cplendmant).each do |b|
          bits = Kino::AC3::Tables::ASYM_BITS[cpl_bap[b]]
          val = (b == cpl_bin) ? cpl_mant : 0
          bw.write_bits(val & ((1 << bits) - 1), bits) if bits > 0
        end
        got_cpl = true
      end
    end

    if lfeon
      7.times do |b|
        bits = Kino::AC3::Tables::ASYM_BITS[lfe_bap[b]]
        bw.write_bits(0, bits) if bits > 0
      end
    end
  end

  frame
end

describe "E-AC-3 Enhanced Coupling (ecplinu)" do
  it "decodes stereo E-AC-3 with ecplinu=1 and exact amplitude scaling (0 dB, -6 dB, mute)" do
    # Reference ch0 = 0 dB (amp=0 -> 1.0), ch1 = -6.02 dB (amp=4 -> 0.5), angle=0, chaos=0
    frame = build_eac3_ecpl_frame(
      acmod: 2,
      ecplbegf: 4, # bin 61
      ecplendf: 6, # bin 145
      amps: [[0, 0, 0, 0, 0, 0], [4, 4, 4, 4, 4, 4]],
      angles: [[0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0]],
      chaos: [[0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0]],
      cpl_bin: 75,
    )

    dec = Kino::AC3.decode(frame, downmix_stereo: false)
    dec.sample_rate.should eq(48_000)
    dec.channels.should eq(2)
    dec.frames.should eq(1536)

    # Compare L and R steady-state blocks (blocks 1..5): R should be exactly 0.5 * L
    l_energy = 0.0
    r_energy = 0.0
    max_diff = 0.0
    (256...1536).each do |i|
      l = dec.samples[i * 2].to_f64
      r = dec.samples[i * 2 + 1].to_f64
      l_energy += l * l
      r_energy += r * r
      d = (r - 0.5 * l).abs
      max_diff = d if d > max_diff
    end

    l_energy.should be > 1.0
    (r_energy / l_energy).should be_close(0.25, 1e-4)
    max_diff.should be < 1e-5

    # Amplitude index 31 (-inf dB mute) on right channel produces zero right channel
    muted = build_eac3_ecpl_frame(
      acmod: 2,
      amps: [[0, 0, 0, 0, 0, 0], [31, 31, 31, 31, 31, 31]],
      cpl_bin: 75,
    )
    dec_muted = Kino::AC3.decode(muted, downmix_stereo: false)
    r_peak = 0.0_f32
    (256...1536).each do |i|
      v = dec_muted.samples[i * 2 + 1].abs
      r_peak = v if v > r_peak
    end
    r_peak.should eq(0.0_f32)
  end

  it "applies phase rotation via ecplangle (-pi inversion and pi/2 quadrature) and ecplangleintrp" do
    # Angle index 32 -> -1.0 * pi -> cos(-pi) = -1, sin(-pi) = 0 -> exact phase inversion!
    inv_frame = build_eac3_ecpl_frame(
      acmod: 2,
      amps: [[0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0]],
      angles: [[0, 0, 0, 0, 0, 0], [32, 32, 32, 32, 32, 32]],
      chaos: [[0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0]],
      cpl_bin: 75,
    )
    dec_inv = Kino::AC3.decode(inv_frame, downmix_stereo: false)
    max_inv_err = 0.0
    (256...1536).each do |i|
      l = dec_inv.samples[i * 2].to_f64
      r = dec_inv.samples[i * 2 + 1].to_f64
      err = (r + l).abs
      max_inv_err = err if err > max_inv_err
    end
    max_inv_err.should be < 1e-5

    # Angle index 16 -> +pi/2 quadrature rotation -> orthogonal to reference channel
    quad_frame = build_eac3_ecpl_frame(
      acmod: 2,
      amps: [[0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0]],
      angles: [[0, 0, 0, 0, 0, 0], [16, 16, 16, 16, 16, 16]],
      chaos: [[0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0]],
      cpl_bin: 75,
    )
    dec_quad = Kino::AC3.decode(quad_frame, downmix_stereo: false)
    r_energy = 0.0
    dot = 0.0
    l_energy = 0.0
    (256...1536).each do |i|
      l = dec_quad.samples[i * 2].to_f64
      r = dec_quad.samples[i * 2 + 1].to_f64
      l_energy += l * l
      r_energy += r * r
      dot += l * r
    end
    r_energy.should be > 0.1
    # Quadrature channel should be nearly orthogonal to in-phase reference
    (dot.abs / Math.sqrt(l_energy * r_energy)).should be < 0.15

    # Angle interpolation (ecplangleintrp = true) across bands with differing angles
    intrp_frame = build_eac3_ecpl_frame(
      acmod: 2,
      ecplangleintrp: true,
      amps: [[0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0]],
      angles: [[0, 0, 0, 0, 0, 0], [0, 8, 16, 24, 32, 40]],
      cpl_bin: 75,
    )
    dec_intrp = Kino::AC3.decode(intrp_frame, downmix_stereo: false)
    dec_intrp.frames.should eq(1536)
    dec_intrp.samples.any? { |s| s.abs > 0.01_f32 }.should be_true
  end

  it "handles chaos decorrelation, transient flag (ecpltrans), custom ecplbndstrc, and per-block updates" do
    # Chaos = 7 (-1.0) with ecpltrans = false vs ecpltrans = true
    frame_chaos_notrans = build_eac3_ecpl_frame(
      acmod: 2,
      ecplbndstrce: true,
      ecplbndstrc: [false, true, false, true], # custom banding over subbands 9..12
      reuse_params_after_blk0: false,          # re-transmit ecplparam1e/2e on blocks 1..5
      amps: [[0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0]],
      angles: [[0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0]],
      chaos: [[0, 0, 0, 0, 0, 0], [7, 7, 7, 7, 7, 7]],
      trans: [false, false],
      cpl_bin: 75,
    )
    frame_chaos_trans = build_eac3_ecpl_frame(
      acmod: 2,
      ecplbndstrce: true,
      ecplbndstrc: [false, true, false, true],
      reuse_params_after_blk0: false,
      amps: [[0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0]],
      angles: [[0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0]],
      chaos: [[0, 0, 0, 0, 0, 0], [7, 7, 7, 7, 7, 7]],
      trans: [false, true],
      cpl_bin: 75,
    )

    dec_nt = Kino::AC3.decode(frame_chaos_notrans, downmix_stereo: false)
    dec_tr = Kino::AC3.decode(frame_chaos_trans, downmix_stereo: false)

    # With ecpltrans=true, chaos amplitude reduction (1 + 0.38*chaos = 0.62) and phase jitter are bypassed,
    # so R matches L closely; with ecpltrans=false, R energy is reduced by chaos compensation.
    r_nt_energy = (256...1536).sum { |i| dec_nt.samples[i * 2 + 1].to_f64 ** 2 }
    r_tr_energy = (256...1536).sum { |i| dec_tr.samples[i * 2 + 1].to_f64 ** 2 }
    r_tr_energy.should be > r_nt_energy * 1.5
  end

  it "decodes 5.1 E-AC-3 with partial enhanced coupling and ECPL + SPX interaction" do
    # 5.1 (acmod = 7, lfeon = true): L, R, Ls, Rs coupled; Center uncoupled
    frame_51 = build_eac3_ecpl_frame(
      acmod: 7,
      lfeon: true,
      ecplbegf: 0, # subband 0 (bin 13, 6-bin narrow subbands!)
      ecplendf: 4, # subband 11 (bin 121)
      chincpl: [true, false, true, true, true],
      amps: Array.new(5) { Array.new(12, 0) },
      angles: Array.new(5) { Array.new(12, 0) },
      chaos: Array.new(5) { Array.new(12, 0) },
      cpl_bin: 20, # inside 6-bin subband 1 (bins 19..24)
    )
    dec_51 = Kino::AC3.decode(frame_51, downmix_stereo: false)
    dec_51.channels.should eq(6)
    dec_51.frames.should eq(1536)

    # L (ch0) and R (ch1 in SMPTE order) have energy; uncoupled Center (ch2) is quiet
    l_e = (256...1536).sum { |i| dec_51.samples[i * 6 + 0].to_f64 ** 2 }
    r_e = (256...1536).sum { |i| dec_51.samples[i * 6 + 1].to_f64 ** 2 }
    c_e = (256...1536).sum { |i| dec_51.samples[i * 6 + 2].to_f64 ** 2 }
    l_e.should be > 1.0
    r_e.should be_close(l_e, 1e-3)
    c_e.should be < 1e-6

    # ECPL + SPX active simultaneously (ecpl_end_subbnd derived from spxbegf)
    frame_spx = build_eac3_ecpl_frame(
      acmod: 2,
      ecplbegf: 3, # subband 5 (bin 49)
      spxinu: true,
      spxbegf: 4, # ecpl_end_subbnd = 9 (bin 97)
      cpl_bin: 65,
    )
    dec_spx = Kino::AC3.decode(frame_spx, downmix_stereo: false)
    dec_spx.channels.should eq(2)
    dec_spx.frames.should eq(1536)
    l_spx_e = (256...1536).sum { |i| dec_spx.samples[i * 2].to_f64 ** 2 }
    l_spx_e.should be > 1.0
  end
end
