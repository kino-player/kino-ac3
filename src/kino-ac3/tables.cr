module Kino::AC3
  module Tables
    SAMPLE_RATES = StaticArray[48000, 44100, 32000]

    BITRATES = StaticArray[
      32, 40, 48, 56, 64, 80, 96, 112, 128,
      160, 192, 224, 256, 320, 384, 448, 512, 576, 640,
    ]

    # ATSC A/52 Table 5.18: Frame size in 16-bit words indexed by [frmsizecod][fscod]
    # Multiply by 2 for frame size in bytes.
    FRAME_SIZE_WORDS = StaticArray[
      StaticArray[64, 69, 96],
      StaticArray[64, 70, 96],
      StaticArray[80, 87, 120],
      StaticArray[80, 88, 120],
      StaticArray[96, 104, 144],
      StaticArray[96, 105, 144],
      StaticArray[112, 121, 168],
      StaticArray[112, 122, 168],
      StaticArray[128, 139, 192],
      StaticArray[128, 140, 192],
      StaticArray[160, 174, 240],
      StaticArray[160, 175, 240],
      StaticArray[192, 208, 288],
      StaticArray[192, 209, 288],
      StaticArray[224, 243, 336],
      StaticArray[224, 244, 336],
      StaticArray[256, 278, 384],
      StaticArray[256, 279, 384],
      StaticArray[320, 348, 480],
      StaticArray[320, 349, 480],
      StaticArray[384, 417, 576],
      StaticArray[384, 418, 576],
      StaticArray[448, 487, 672],
      StaticArray[448, 488, 672],
      StaticArray[512, 557, 768],
      StaticArray[512, 558, 768],
      StaticArray[640, 696, 960],
      StaticArray[640, 697, 960],
      StaticArray[768, 835, 1152],
      StaticArray[768, 836, 1152],
      StaticArray[896, 975, 1344],
      StaticArray[896, 976, 1344],
      StaticArray[1024, 1114, 1536],
      StaticArray[1024, 1115, 1536],
      StaticArray[1152, 1253, 1728],
      StaticArray[1152, 1254, 1728],
      StaticArray[1280, 1393, 1920],
      StaticArray[1280, 1394, 1920],
    ]

    # Number of full-bandwidth channels for acmod 0..7
    NFCHANS = StaticArray[2, 1, 2, 3, 3, 4, 4, 5]

    # Center mix level (Table 5.9): -3.0 dB, -4.5 dB, -6.0 dB, reserved (-4.5 dB)
    CMIXLEV = StaticArray[0.7071067811865476, 0.5946035575013605, 0.5, 0.5946035575013605]

    # Surround mix level (Table 5.10): -3.0 dB, -6.0 dB, -inf, reserved (-6.0 dB)
    SURMIXLEV = StaticArray[0.7071067811865476, 0.5, 0.0, 0.5]

    # E-AC-3 3-bit mix level table (A/52 Annex E Table E.8):
    # +3.0 dB, +1.5 dB, 0.0 dB, -1.5 dB, -3.0 dB, -4.5 dB, -6.0 dB, -inf
    EAC3_MIXLEV = StaticArray[
      1.4142135623730951,
      1.1892071150027210,
      1.0,
      0.8408964152537145,
      0.7071067811865476,
      0.5946035575013605,
      0.5,
      0.0,
    ]

    # E-AC-3 blocks per frame indexed by numblkscod (0..3)
    EAC3_NUM_BLOCKS = StaticArray[1, 2, 3, 6]

    # E-AC-3 default coupling band structure (A/52E Table E.16)
    EAC3_DEF_CPL_BND_STRC = StaticArray[
      false, false, false, false, false, false, false, false, true,
      false, true, true, false, true, true, true, true, true,
    ]

    # E-AC-3 default SPX band structure (A/52E Table E.15)
    EAC3_DEF_SPX_BND_STRC = StaticArray[
      false, false, false, false, false, false, false, false,
      true, false, true, false, true, false, true, false, true,
    ]

    # E-AC-3 Enhanced Coupling sub-band transform start bin boundaries (A/52E Table E3.9)
    # Sub-bands 0..3 have 6 bins each; sub-bands 4..21 have 12 bins each; index 22 is upper limit (253).
    EAC3_ECPL_SUBBND_TAB = StaticArray[
      13, 19, 25, 31, 37, 49, 61, 73, 85, 97, 109, 121,
      133, 145, 157, 169, 181, 193, 205, 217, 229, 241, 253,
    ]

    # E-AC-3 Default Enhanced Coupling banding structure (A/52E Table E2.13)
    # false = starts a new band, true = combines with previous band.
    EAC3_DEF_ECPL_BND_STRC = StaticArray[
      false, false, false, false, false, false, false, false, false,
      true, false, true, false, true, false, true, true, true,
      false, true, true, true,
    ]

    # E-AC-3 Enhanced Coupling amplitude table (A/52E Table E3.10)
    # ampbnd = (ecplampmanttab[i] / 32) * 2^(-ecplampexptab[i]), with index 31 = 0.0 (-inf dB).
    EAC3_ECPL_AMP_TAB = begin
      mant_pattern = StaticArray[0x1b, 0x17, 0x13, 0x10]
      tbl = StaticArray(Float64, 32).new(0.0)
      tbl[0] = 1.0 # exp = 0, mant = 0x20 (32 / 32)
      i = 1
      while i < 31
        exp = (i - 1) // 4
        mant = mant_pattern[(i - 1) % 4]
        tbl[i] = Math.ldexp(mant.to_f64 / 32.0, -exp)
        i += 1
      end
      tbl[31] = 0.0
      tbl
    end

    # E-AC-3 Enhanced Coupling angle table (A/52E Table E3.11)
    # Normalized angle in [-1.0, +0.96875]; multiply by Math::PI for radians.
    EAC3_ECPL_ANGLE_TAB = StaticArray(Float64, 64).new do |i|
      i < 32 ? (i.to_f64 / 32.0) : ((i - 64).to_f64 / 32.0)
    end

    # E-AC-3 Enhanced Coupling chaos scaling table (A/52E Table E3.12)
    EAC3_ECPL_CHAOS_TAB = StaticArray[
      0.0, -1.0 / 7.0, -2.0 / 7.0, -3.0 / 7.0,
      -4.0 / 7.0, -5.0 / 7.0, -6.0 / 7.0, -1.0,
    ]

    # CRC-16-IBM (ATSC A/52 §7.11, polynomial 0x8005, MSB-first) byte lookup table
    CRC16_TAB = begin
      tbl = StaticArray(UInt16, 256).new(0_u16)
      256.times do |i|
        crc = (i.to_u16 << 8)
        8.times do
          if (crc & 0x8000_u16) != 0_u16
            crc = ((crc << 1) ^ 0x8005_u16)
          else
            crc = (crc << 1)
          end
        end
        tbl[i] = crc
      end
      tbl
    end

    # Computes ATSC A/52 CRC-16-IBM (poly 0x8005, init 0x0000) over `data`.
    def self.crc16(data : Bytes, init : UInt16 = 0_u16) : UInt16
      crc = init
      tab = CRC16_TAB.to_unsafe
      i = 0
      n = data.size
      while i < n
        idx = ((crc >> 8) ^ data[i].to_u16) & 0xFF_u16
        crc = (crc << 8) ^ tab[idx]
        i += 1
      end
      crc
    end

    # Multiplies two polynomials in GF(2)[x] modulo P(x) = x^16 + x^15 + x^2 + 1 (0x18005).
    def self.crc16_mul_poly(a : UInt32, b : UInt32) : UInt32
      res = 0_u32
      while b != 0_u32
        res ^= a if (b & 1_u32) != 0_u32
        a <<= 1
        a ^= 0x18005_u32 if (a & 0x10000_u32) != 0_u32
        b >>= 1
      end
      res
    end

    # Computes a^n mod P(x) in GF(2)[x] / (0x18005).
    def self.crc16_pow_poly(a : UInt32, n : Int32) : UInt32
      res = 1_u32
      exp = n
      base = a
      while exp > 0
        res = crc16_mul_poly(res, base) if (exp & 1) != 0
        base = crc16_mul_poly(base, base)
        exp >>= 1
      end
      res
    end

    # Computes ATSC A/52 `crc1` for the first 5/8 of a frame where `payload` is
    # `frame[4...crc1_bytes]` so that `crc16(frame[2...crc1_bytes]) == 0`.
    def self.compute_crc1(payload : Bytes) : UInt16
      c_pay = crc16(payload).to_u32
      # x^(-1) mod 0x18005 = 0xC002 (since x * (x^15 + x^14 + x) = x^16 + x^15 + x^2 = 1 mod P)
      inv = crc16_pow_poly(0xC002_u32, payload.size * 8 + 16)
      crc16_mul_poly(c_pay, inv).to_u16
    end

    # E-AC-3 6-block frame exponent strategy table (A/52E Table E.14)
    # 0=REUSE, 1=D15, 2=D25, 3=D45
    # Bits 4..0 of index correspond to whether blocks 1..5 carry new exponents;
    # run length 1 -> D45 (3), run length 2 -> D25 (2), run length >= 3 -> D15 (1).
    EAC3_FRM_EXPSTR = begin
      tbl = StaticArray(StaticArray(Int32, 6), 32).new { StaticArray[0, 0, 0, 0, 0, 0] }
      32.times do |idx|
        row = StaticArray[0, 0, 0, 0, 0, 0]
        # Build mask of blocks with new exponents (block 0 always has new exponents)
        new_blk = StaticArray(Bool, 6).new(false)
        new_blk[0] = true
        5.times do |b|
          new_blk[b + 1] = ((idx >> (4 - b)) & 1) != 0
        end

        blk = 0
        while blk < 6
          run = 1
          while blk + run < 6 && !new_blk[blk + run]
            run += 1
          end
          row[blk] = case run
                     when 1    then 3 # D45
                     when 2, 3 then 2 # D25
                     else           1 # D15
                     end
          blk += run
        end
        tbl[idx] = row
      end
      tbl
    end

    # E-AC-3 AHT GAQ gain codes -> bits per 6-sample mantissa group (A/52E Table E.20)
    # 0 = 0 bits, 1 = 1-bit VQ (9 bits/6), 2 = 1.67-bit VQ (10 bits/6), 3..6 = 2..5 bits
    EAC3_AHT_BAP_BITS = StaticArray[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15]

    # E-AC-3 GAQ gain values for 3-level, 5-level, 7-level, 15-level, etc. (A/52E §E.3.3.2)
    EAC3_GAQ_LEVELS = StaticArray[0, 3, 5, 7, 9, 15, 31, 63, 127, 255, 511, 1023, 2047, 4095, 8191, 16383]
    EAC3_GAQ_BITS   = StaticArray[0, 2, 3, 3, 4, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14]

    # Bit allocation tables (ATSC A/52 §7.2)
    SLOW_DECAY = StaticArray[0x0f, 0x11, 0x13, 0x15]
    FAST_DECAY = StaticArray[0x3f, 0x53, 0x67, 0x7b]
    SLOW_GAIN  = StaticArray[0x540, 0x4d8, 0x478, 0x410]
    DB_PER_BIT = StaticArray[0x000, 0x700, 0x900, 0xb00]
    FLOOR_TAB  = StaticArray[0x2f0, 0x2b0, 0x270, 0x230, 0x1f0, 0x170, 0x0f0, -0x0800]
    FAST_GAIN  = StaticArray[0x080, 0x100, 0x180, 0x200, 0x280, 0x300, 0x380, 0x400]

    # Banding structure (Table 7.12): starting bin and width for each of the 50 bands
    BAND_START = StaticArray[
      0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15,
      16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27,
      28, 31, 34, 37, 40, 43, 46,
      49, 55, 61, 67, 73, 79,
      85, 97, 109, 121,
      133, 157, 181, 205, 229,
    ]

    BAND_SIZE = StaticArray[
      1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
      1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
      3, 3, 3, 3, 3, 3, 3,
      6, 6, 6, 6, 6, 6,
      12, 12, 12, 12,
      24, 24, 24, 24, 24,
    ]

    # Maps frequency bin (0..255) -> masking band (0..49)
    MASK_TAB = begin
      arr = StaticArray(Int32, 256).new(49)
      50.times do |b|
        s = BAND_START[b]
        w = BAND_SIZE[b]
        w.times do |k|
          arr[s + k] = b if s + k < 256
        end
      end
      arr
    end

    # ATSC A/52 Table 7.22: Log-addition table (latab[260])
    LOG_ADD_TAB = StaticArray[
      0x0040, 0x003f, 0x003e, 0x003d, 0x003c, 0x003b, 0x003a, 0x0039, 0x0038, 0x0037,
      0x0036, 0x0035, 0x0034, 0x0034, 0x0033, 0x0032, 0x0031, 0x0030, 0x002f, 0x002f,
      0x002e, 0x002d, 0x002c, 0x002c, 0x002b, 0x002a, 0x0029, 0x0029, 0x0028, 0x0027,
      0x0026, 0x0026, 0x0025, 0x0024, 0x0024, 0x0023, 0x0023, 0x0022, 0x0021, 0x0021,
      0x0020, 0x0020, 0x001f, 0x001e, 0x001e, 0x001d, 0x001d, 0x001c, 0x001c, 0x001b,
      0x001b, 0x001a, 0x001a, 0x0019, 0x0019, 0x0018, 0x0018, 0x0017, 0x0017, 0x0016,
      0x0016, 0x0015, 0x0015, 0x0015, 0x0014, 0x0014, 0x0013, 0x0013, 0x0013, 0x0012,
      0x0012, 0x0012, 0x0011, 0x0011, 0x0011, 0x0010, 0x0010, 0x0010, 0x000f, 0x000f,
      0x000f, 0x000e, 0x000e, 0x000e, 0x000d, 0x000d, 0x000d, 0x000d, 0x000c, 0x000c,
      0x000c, 0x000c, 0x000b, 0x000b, 0x000b, 0x000b, 0x000a, 0x000a, 0x000a, 0x000a,
      0x000a, 0x0009, 0x0009, 0x0009, 0x0009, 0x0009, 0x0008, 0x0008, 0x0008, 0x0008,
      0x0008, 0x0008, 0x0007, 0x0007, 0x0007, 0x0007, 0x0007, 0x0007, 0x0006, 0x0006,
      0x0006, 0x0006, 0x0006, 0x0006, 0x0006, 0x0006, 0x0005, 0x0005, 0x0005, 0x0005,
      0x0005, 0x0005, 0x0005, 0x0005, 0x0004, 0x0004, 0x0004, 0x0004, 0x0004, 0x0004,
      0x0004, 0x0004, 0x0004, 0x0004, 0x0004, 0x0003, 0x0003, 0x0003, 0x0003, 0x0003,
      0x0003, 0x0003, 0x0003, 0x0003, 0x0003, 0x0003, 0x0003, 0x0003, 0x0003, 0x0002,
      0x0002, 0x0002, 0x0002, 0x0002, 0x0002, 0x0002, 0x0002, 0x0002, 0x0002, 0x0002,
      0x0002, 0x0002, 0x0002, 0x0002, 0x0002, 0x0002, 0x0002, 0x0002, 0x0001, 0x0001,
      0x0001, 0x0001, 0x0001, 0x0001, 0x0001, 0x0001, 0x0001, 0x0001, 0x0001, 0x0001,
      0x0001, 0x0001, 0x0001, 0x0001, 0x0001, 0x0001, 0x0001, 0x0001, 0x0001, 0x0001,
      0x0001, 0x0001, 0x0001, 0x0001, 0x0001, 0x0001, 0x0001, 0x0001, 0x0001, 0x0001,
      0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
      0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
      0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
      0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
      0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000,
    ]

    # ATSC A/52 Table 7.23: Hearing threshold table hth[50][3] (48 kHz, 44.1 kHz, 32 kHz)
    HEARING_THRESH = StaticArray[
      StaticArray[0x04d0, 0x04f0, 0x0580],
      StaticArray[0x04d0, 0x04f0, 0x0580],
      StaticArray[0x0440, 0x0460, 0x04b0],
      StaticArray[0x0400, 0x0410, 0x0450],
      StaticArray[0x03e0, 0x03e0, 0x0420],
      StaticArray[0x03c0, 0x03d0, 0x03f0],
      StaticArray[0x03b0, 0x03c0, 0x03e0],
      StaticArray[0x03b0, 0x03b0, 0x03d0],
      StaticArray[0x03a0, 0x03b0, 0x03c0],
      StaticArray[0x03a0, 0x03a0, 0x03b0],
      StaticArray[0x03a0, 0x03a0, 0x03b0],
      StaticArray[0x03a0, 0x03a0, 0x03b0],
      StaticArray[0x03a0, 0x03a0, 0x03a0],
      StaticArray[0x0390, 0x03a0, 0x03a0],
      StaticArray[0x0390, 0x0390, 0x03a0],
      StaticArray[0x0390, 0x0390, 0x03a0],
      StaticArray[0x0380, 0x0390, 0x03a0],
      StaticArray[0x0380, 0x0380, 0x03a0],
      StaticArray[0x0370, 0x0380, 0x03a0],
      StaticArray[0x0370, 0x0380, 0x03a0],
      StaticArray[0x0360, 0x0370, 0x0390],
      StaticArray[0x0360, 0x0370, 0x0390],
      StaticArray[0x0350, 0x0360, 0x0390],
      StaticArray[0x0350, 0x0360, 0x0390],
      StaticArray[0x0340, 0x0350, 0x0380],
      StaticArray[0x0340, 0x0350, 0x0380],
      StaticArray[0x0330, 0x0340, 0x0380],
      StaticArray[0x0320, 0x0340, 0x0370],
      StaticArray[0x0310, 0x0320, 0x0360],
      StaticArray[0x0300, 0x0310, 0x0350],
      StaticArray[0x02f0, 0x0300, 0x0340],
      StaticArray[0x02f0, 0x02f0, 0x0330],
      StaticArray[0x02f0, 0x02f0, 0x0320],
      StaticArray[0x02f0, 0x02f0, 0x0310],
      StaticArray[0x0300, 0x02f0, 0x0300],
      StaticArray[0x0310, 0x0300, 0x02f0],
      StaticArray[0x0340, 0x0320, 0x02f0],
      StaticArray[0x0390, 0x0350, 0x02f0],
      StaticArray[0x03e0, 0x0390, 0x0300],
      StaticArray[0x0420, 0x03e0, 0x0310],
      StaticArray[0x0460, 0x0420, 0x0330],
      StaticArray[0x0490, 0x0450, 0x0350],
      StaticArray[0x04a0, 0x04a0, 0x03c0],
      StaticArray[0x0460, 0x0490, 0x0410],
      StaticArray[0x0440, 0x0460, 0x0470],
      StaticArray[0x0440, 0x0440, 0x04a0],
      StaticArray[0x0520, 0x0480, 0x0460],
      StaticArray[0x0800, 0x0630, 0x0440],
      StaticArray[0x0840, 0x0840, 0x0450],
      StaticArray[0x0840, 0x0840, 0x04e0],
    ]

    # ATSC A/52 Table 7.24: Bit allocation pointer table (baptab[64])
    BAP_TAB = StaticArray[
      0, 1, 1, 1, 1, 1, 2, 2, 3, 3, 3, 4, 4, 5, 5, 6,
      6, 6, 6, 7, 7, 7, 7, 8, 8, 8, 8, 9, 9, 9, 9, 10,
      10, 10, 10, 11, 11, 11, 11, 12, 12, 12, 12, 13, 13, 13, 13, 14,
      14, 14, 14, 14, 14, 14, 14, 15, 15, 15, 15, 15, 15, 15, 15, 15,
    ]

    # Symmetric quantization tables (ATSC A/52 Tables 7.27 - 7.31)
    Q3_TAB = StaticArray[-2.0 / 3.0, 0.0, 2.0 / 3.0]
    Q5_TAB = StaticArray[-4.0 / 5.0, -2.0 / 5.0, 0.0, 2.0 / 5.0, 4.0 / 5.0]
    Q7_TAB = StaticArray[
      -6.0 / 7.0, -4.0 / 7.0, -2.0 / 7.0, 0.0,
      2.0 / 7.0, 4.0 / 7.0, 6.0 / 7.0,
    ]
    Q11_TAB = StaticArray[
      -10.0 / 11.0, -8.0 / 11.0, -6.0 / 11.0, -4.0 / 11.0, -2.0 / 11.0, 0.0,
      2.0 / 11.0, 4.0 / 11.0, 6.0 / 11.0, 8.0 / 11.0, 10.0 / 11.0,
    ]
    Q15_TAB = StaticArray[
      -14.0 / 15.0, -12.0 / 15.0, -10.0 / 15.0, -8.0 / 15.0,
      -6.0 / 15.0, -4.0 / 15.0, -2.0 / 15.0, 0.0,
      2.0 / 15.0, 4.0 / 15.0, 6.0 / 15.0, 8.0 / 15.0,
      10.0 / 15.0, 12.0 / 15.0, 14.0 / 15.0,
    ]

    # Asymmetric mantissa bit widths for bap 6..15 (index = bap)
    ASYM_BITS = StaticArray[0, 0, 0, 0, 0, 0, 5, 6, 7, 8, 9, 10, 11, 12, 14, 16]

    # Rematrixing band boundaries (start, end exclusive)
    REMAT_BANDS = StaticArray[
      {13, 25},
      {25, 37},
      {37, 61},
      {61, 253},
    ]

    # Precomputed exponent ungrouping table: 7-bit code (0..124) -> 3 differential codes (-2..+2)
    UNGROUP_EXP = begin
      tbl = StaticArray(StaticArray(Int32, 3), 125).new { StaticArray[0, 0, 0] }
      125.times do |i|
        e0 = (i // 25) - 2
        e1 = ((i // 5) % 5) - 2
        e2 = (i % 5) - 2
        tbl[i] = StaticArray[e0, e1, e2]
      end
      tbl
    end

    # Precomputed 2^(-exp) scale table for exp 0..31
    EXP_SCALE = StaticArray(Float64, 32).new { |e| Math.ldexp(1.0, -e) }

    # Modified Bessel function of the first kind I0(x) for KBD window generation
    private def self.bessel_i0(x : Float64) : Float64
      sum = 1.0
      term = 1.0
      half_x = x * 0.5
      k = 1
      while k < 40
        term *= (half_x / k) * (half_x / k)
        sum += term
        break if term < sum * 1e-16
        k += 1
      end
      sum
    end

    # ATSC A/52 §7.9.3 Kaiser-Bessel-Derived (KBD) window (alpha = 5, N = 512, first 256 samples).
    # Symmetric: w[511 - n] = w[n], and w[n]^2 + w[255 - n]^2 = 1.
    KBD_WINDOW = begin
      alpha_pi = 5.0 * Math::PI
      n_half = 256
      w_kaiser = Array(Float64).new(n_half + 1, 0.0)
      denom = bessel_i0(alpha_pi)
      (n_half + 1).times do |n|
        t = (2.0 * n / n_half) - 1.0
        arg = 1.0 - t * t
        arg = 0.0 if arg < 0.0
        w_kaiser[n] = bessel_i0(alpha_pi * Math.sqrt(arg)) / denom
      end

      cumsum = Array(Float64).new(n_half + 1, 0.0)
      acc = 0.0
      (n_half + 1).times do |n|
        acc += w_kaiser[n]
        cumsum[n] = acc
      end
      total = cumsum[n_half]

      win = StaticArray(Float64, 256).new(0.0)
      256.times do |n|
        win[n] = Math.sqrt(cumsum[n] / total)
      end
      win
    end
  end
end
