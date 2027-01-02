module Kino::AC3
  # Shared ATSC A/52 §7.2.2 parametric bit allocation engine used by both
  # `FrameDecoder` and `Encoder` to guarantee bit-exact agreement on `bap`.
  class BitAllocation
    @psd = Array(Int32).new(256, 0)
    @bndpsd = Array(Int32).new(50, 0)
    @excite = Array(Int32).new(50, 0)
    @mask = Array(Int32).new(50, 0)

    def compute_bap(
      *,
      start : Int32,
      stop : Int32,
      exps : Array(Int32),
      bap : Array(Int32),
      fscod : Int32,
      sdecay : Int32,
      fdecay : Int32,
      sgain : Int32,
      dbknee : Int32,
      floor : Int32,
      fgain : Int32,
      csnroffst : Int32,
      fsnroffst : Int32,
      cplfleak : Int32 = 0,
      cplsleak : Int32 = 0,
      deltbae : Int32 = 2,
      deltnseg : Int32 = 0,
      deltoffst : Indexable(Int32)? = nil,
      deltlen : Indexable(Int32)? = nil,
      deltba : Indexable(Int32)? = nil,
    ) : Nil
      if csnroffst == 0 && fsnroffst == 0
        i = start
        while i < stop
          bap[i] = 0
          i += 1
        end
        return
      end

      snroffset = (((csnroffst - 15) << 4) + fsnroffst) << 2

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
          slowleak = @bndpsd[b] - sgain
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
          fastleak -= fdecay
          fl_cand = @bndpsd[b] - fgain
          fastleak = fl_cand if fl_cand > fastleak
          slowleak -= sdecay
          sl_cand = @bndpsd[b] - sgain
          slowleak = sl_cand if sl_cand > slowleak
          ex1 = fastleak - lowcomp
          @excite[b] = ex1 > slowleak ? ex1 : slowleak
          b += 1
        end
        begin_band = 22
      else
        begin_band = bndstrt
        fastleak = (cplfleak << 8) + 768
        slowleak = (cplsleak << 8) + 768
      end

      b = begin_band
      while b < bndend
        fastleak -= fdecay
        fl_cand = @bndpsd[b] - fgain
        fastleak = fl_cand if fl_cand > fastleak
        slowleak -= sdecay
        sl_cand = @bndpsd[b] - sgain
        slowleak = sl_cand if sl_cand > slowleak
        @excite[b] = fastleak > slowleak ? fastleak : slowleak
        b += 1
      end

      # Step 4: Masking curve
      b = bndstrt
      while b < bndend
        ex = @excite[b]
        if @bndpsd[b] < dbknee
          ex += (dbknee - @bndpsd[b]) >> 2
        end
        hth = Tables::HEARING_THRESH[b][fscod]
        @mask[b] = ex > hth ? ex : hth
        b += 1
      end

      # Step 5: Delta bit allocation (0 = reuse, 1 = new)
      if (deltbae == 0 || deltbae == 1) && deltoffst && deltlen && deltba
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
        m = @mask[j] - snroffset - floor
        m = 0 if m < 0
        m = (m & 0x1fe0) + floor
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
  end
end
