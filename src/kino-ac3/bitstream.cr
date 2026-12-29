module Kino::AC3
  # MSB-first bitstream reader over an AC-3 frame byte slice.
  class BitReader
    getter bit_pos : Int32 = 0
    @data : Bytes
    @total_bits : Int32

    def initialize(@data : Bytes)
      @total_bits = @data.size * 8
    end

    def bits_remaining : Int32
      @total_bits - @bit_pos
    end

    def read_bit : Int32
      if @bit_pos >= @total_bits
        raise Error.new("Unexpected end of AC-3 bitstream")
      end
      byte_idx = @bit_pos >> 3
      bit_idx = 7 - (@bit_pos & 7)
      @bit_pos += 1
      ((@data[byte_idx] >> bit_idx) & 1_u8).to_i32
    end

    def read_bool : Bool
      read_bit != 0
    end

    def read_bits(n : Int32) : Int32
      return 0 if n == 0
      if @bit_pos + n > @total_bits
        raise Error.new("Unexpected end of AC-3 bitstream (need #{n} bits, have #{bits_remaining})")
      end

      val = 0
      remaining = n
      while remaining > 0
        byte_idx = @bit_pos >> 3
        bit_offset = @bit_pos & 7
        avail = 8 - bit_offset
        take = remaining < avail ? remaining : avail
        shift = avail - take
        mask = (1 << take) - 1
        bits = ((@data[byte_idx].to_i32 >> shift) & mask)
        val = (val << take) | bits
        @bit_pos += take
        remaining -= take
      end
      val
    end

    def read_signed_bits(n : Int32) : Int32
      val = read_bits(n)
      sign_bit = 1 << (n - 1)
      if (val & sign_bit) != 0
        val - (1 << n)
      else
        val
      end
    end

    def skip_bits(n : Int32) : Nil
      if @bit_pos + n > @total_bits
        raise Error.new("Unexpected end of AC-3 bitstream while skipping #{n} bits")
      end
      @bit_pos += n
    end
  end
end
