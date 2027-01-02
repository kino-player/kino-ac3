module Kino::AC3
  # Fast radix-2 FFT-based 512-point (long) and 256-point (short) IMDCT
  # implementing ATSC A/52 §7.9.4.
  class IMDCT
    # Precomputed twiddles for 128-pt FFT (long block) and 64-pt FFT (short block)
    @pre_cos_256 = StaticArray(Float64, 128).new(0.0)
    @pre_sin_256 = StaticArray(Float64, 128).new(0.0)
    @pre_cos_128 = StaticArray(Float64, 64).new(0.0)
    @pre_sin_128 = StaticArray(Float64, 64).new(0.0)

    # Scratch buffers (reused across calls to avoid allocations)
    @fft_re = StaticArray(Float64, 128).new(0.0)
    @fft_im = StaticArray(Float64, 128).new(0.0)
    @dct_out = StaticArray(Float64, 256).new(0.0)
    @mdct_in = StaticArray(Float64, 256).new(0.0)
    @x_even = StaticArray(Float64, 128).new(0.0)
    @x_odd = StaticArray(Float64, 128).new(0.0)
    @dct_s1 = StaticArray(Float64, 128).new(0.0)
    @dct_s2 = StaticArray(Float64, 128).new(0.0)

    def initialize
      # Pre/post twiddle for DCT-IV of length M = 256 (H = 128):
      # exp(-i * pi / 256 * (j + 0.125))
      128.times do |j|
        angle = Math::PI / 256.0 * (j + 0.125)
        @pre_cos_256[j] = Math.cos(angle)
        @pre_sin_256[j] = Math.sin(angle)
      end

      # Pre/post twiddle for DCT-IV of length M = 128 (H = 64):
      # exp(-i * pi / 128 * (j + 0.125))
      64.times do |j|
        angle = Math::PI / 128.0 * (j + 0.125)
        @pre_cos_128[j] = Math.cos(angle)
        @pre_sin_128[j] = Math.sin(angle)
      end
    end

    # Computes 512-point long IMDCT of 256 spectral coefficients `coeffs[0...256]`,
    # applies KBD window and overlap-add with `delay[0...256]`,
    # writes 256 output PCM samples into `output[0...256]`, and updates `delay[0...256]`.
    def imdct_512(
      coeffs : Pointer(Float64),
      delay : Pointer(Float64),
      output : Pointer(Float64),
    ) : Nil
      dct4_256(coeffs, @dct_out.to_unsafe)

      win = Tables::KBD_WINDOW.to_unsafe
      z = @dct_out.to_unsafe

      # A/52 §7.9.4: y[n] = -2 * sum X[k] cos(pi/256 * (n + 128.5) * (k + 0.5))
      # First half (n = 0..255) windowed by win[n] and added to delay[n]:
      #   n = 0..127:   y[n] = -2 * z[n + 128]
      #   n = 128..255: y[n] = +2 * z[383 - n]
      # Second half (n = 256..511) windowed by win[511 - n] stored into new delay[0..255]:
      #   n = 256..383 (i = 0..127):   y[n] = +2 * z[127 - i]
      #   n = 384..511 (i = 128..255): y[n] = +2 * z[i - 128]
      i = 0
      while i < 128
        y0 = -2.0 * z[i + 128]
        output[i] = y0 * win[i] + delay[i]

        y1 = 2.0 * z[255 - i]
        output[i + 128] = y1 * win[i + 128] + delay[i + 128]

        y2 = 2.0 * z[127 - i]
        delay[i] = y2 * win[255 - i]

        y3 = 2.0 * z[i]
        delay[i + 128] = y3 * win[127 - i]

        i += 1
      end
    end

    # Computes 512-point forward long MDCT (exact mathematical dual of `imdct_512`).
    # Windows `[delay[0...256], input[0...256]]` with the 512-point symmetric KBD window,
    # writes 256 spectral coefficients into `coeffs[0...256]`, and copies `input[0...256]`
    # into `delay[0...256]`.
    def mdct_512(
      input : Pointer(Float64),
      delay : Pointer(Float64),
      coeffs : Pointer(Float64),
    ) : Nil
      win = Tables::KBD_WINDOW.to_unsafe
      f = @mdct_in.to_unsafe

      # Windowed 512-sample block:
      #   u[0..255]   = delay[n] * win[n]
      #   u[256..511] = input[n - 256] * win[511 - n]
      # Fold into 256-point DCT-IV input matching A/52 §7.9.4 cosine symmetries:
      #   f[i]       = u[384 + i] + u[383 - i]   (i = 0..127)
      #   f[128 + i] = -u[i] + u[255 - i]        (i = 0..127)
      i = 0
      while i < 128
        f[i] = input[128 + i] * win[127 - i] + input[127 - i] * win[128 + i]
        f[128 + i] = -delay[i] * win[i] + delay[255 - i] * win[255 - i]
        i += 1
      end

      dct4_256(f, coeffs)

      scale = 1.0 / 256.0
      k = 0
      while k < 256
        coeffs[k] = coeffs[k] * scale
        delay[k] = input[k]
        k += 1
      end
    end

    # Computes two 256-point short IMDCTs (blksw == 1) from interleaved even/odd
    # spectral coefficients `coeffs[0...256]`, applies 512-point KBD window and
    # overlap-add with `delay[0...256]`, writes 256 samples to `output`, updates `delay`.
    def imdct_256(
      coeffs : Pointer(Float64),
      delay : Pointer(Float64),
      output : Pointer(Float64),
    ) : Nil
      i = 0
      while i < 128
        @x_even[i] = coeffs[2 * i]
        @x_odd[i] = coeffs[2 * i + 1]
        i += 1
      end

      dct4_128(@x_even.to_unsafe, @dct_s1.to_unsafe)
      dct4_128(@x_odd.to_unsafe, @dct_s2.to_unsafe)

      win = Tables::KBD_WINDOW.to_unsafe
      z1 = @dct_s1.to_unsafe
      z2 = @dct_s2.to_unsafe

      # Short block first half (0..255) has odd symmetry around 127.5:
      #   i = 0..127:   y[i]       = -2 * z1[i]
      #   i = 128..255: y[i]       = +2 * z1[255 - i]
      # Short block second half (256..511) has even symmetry around 383.5:
      #   i = 0..127:   y[256 + i] = +2 * z2[127 - i]
      #   i = 128..255: y[256 + i] = +2 * z2[i - 128]
      i = 0
      while i < 128
        y0 = -2.0 * z1[i]
        output[i] = y0 * win[i] + delay[i]

        y1 = 2.0 * z1[127 - i]
        output[i + 128] = y1 * win[i + 128] + delay[i + 128]

        y2 = 2.0 * z2[127 - i]
        delay[i] = y2 * win[255 - i]

        y3 = 2.0 * z2[i]
        delay[i + 128] = y3 * win[127 - i]

        i += 1
      end
    end

    # Exact length-256 DCT-IV via 128-point complex radix-2 FFT.
    private def dct4_256(x : Pointer(Float64), dst : Pointer(Float64)) : Nil
      re = @fft_re.to_unsafe
      im = @fft_im.to_unsafe
      pc = @pre_cos_256.to_unsafe
      ps = @pre_sin_256.to_unsafe

      j = 0
      while j < 128
        ur = x[2 * j]
        ui = x[255 - 2 * j]
        c = pc[j]
        s = ps[j]
        # (ur + i*ui) * (c - i*s) = (ur*c + ui*s) + i*(ui*c - ur*s)
        re[j] = ur * c + ui * s
        im[j] = ui * c - ur * s
        j += 1
      end

      fft_radix2(re, im, 128)

      p = 0
      while p < 128
        vr = re[p]
        vi = im[p]
        c = pc[p]
        s = ps[p]
        # (vr + i*vi) * (c - i*s)
        br = vr * c + vi * s
        bi = vi * c - vr * s
        dst[2 * p] = br
        dst[255 - 2 * p] = -bi
        p += 1
      end
    end

    # Exact length-128 DCT-IV via 64-point complex radix-2 FFT.
    private def dct4_128(x : Pointer(Float64), dst : Pointer(Float64)) : Nil
      re = @fft_re.to_unsafe
      im = @fft_im.to_unsafe
      pc = @pre_cos_128.to_unsafe
      ps = @pre_sin_128.to_unsafe

      j = 0
      while j < 64
        ur = x[2 * j]
        ui = x[127 - 2 * j]
        c = pc[j]
        s = ps[j]
        re[j] = ur * c + ui * s
        im[j] = ui * c - ur * s
        j += 1
      end

      fft_radix2(re, im, 64)

      p = 0
      while p < 64
        vr = re[p]
        vi = im[p]
        c = pc[p]
        s = ps[p]
        br = vr * c + vi * s
        bi = vi * c - vr * s
        dst[2 * p] = br
        dst[127 - 2 * p] = -bi
        p += 1
      end
    end

    # In-place iterative Cooley-Tukey radix-2 forward FFT (exp(-i * 2*pi*k*n/N)).
    private def fft_radix2(re : Pointer(Float64), im : Pointer(Float64), n : Int32) : Nil
      # Bit-reversal permutation
      j = 0
      i = 1
      while i < n
        bit = n >> 1
        while (j & bit) != 0
          j ^= bit
          bit >>= 1
        end
        j ^= bit
        if i < j
          tr = re[i]; re[i] = re[j]; re[j] = tr
          ti = im[i]; im[i] = im[j]; im[j] = ti
        end
        i += 1
      end

      # Butterfly stages
      len = 2
      while len <= n
        half = len >> 1
        ang = -2.0 * Math::PI / len
        wlen_r = Math.cos(ang)
        wlen_i = Math.sin(ang)

        base = 0
        while base < n
          wr = 1.0
          wi = 0.0
          k = 0
          while k < half
            idx1 = base + k
            idx2 = idx1 + half
            ur = re[idx1]
            ui = im[idx1]
            vr = re[idx2] * wr - im[idx2] * wi
            vi = re[idx2] * wi + im[idx2] * wr
            re[idx1] = ur + vr
            im[idx1] = ui + vi
            re[idx2] = ur - vr
            im[idx2] = ui - vi

            nwr = wr * wlen_r - wi * wlen_i
            wi = wr * wlen_i + wi * wlen_r
            wr = nwr
            k += 1
          end
          base += len
        end
        len <<= 1
      end
    end
  end
end
