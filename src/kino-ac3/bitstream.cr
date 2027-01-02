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

  # MSB-first bitstream writer over a pre-allocated AC-3 frame byte slice.
  class BitWriter
    getter bit_pos : Int32 = 0
    @data : Bytes
    @total_bits : Int32

    def initialize(@data : Bytes)
      @total_bits = @data.size * 8
    end

    def bits_remaining : Int32
      @total_bits - @bit_pos
    end

    def write_bit(bit : Int32) : Nil
      if @bit_pos >= @total_bits
        raise Error.new("AC-3 bitstream writer overflow")
      end
      if (bit & 1) != 0
        byte_idx = @bit_pos >> 3
        bit_idx = 7 - (@bit_pos & 7)
        @data[byte_idx] = @data[byte_idx] | (1_u8 << bit_idx)
      end
      @bit_pos += 1
    end

    def write_bool(val : Bool) : Nil
      write_bit(val ? 1 : 0)
    end

    def write_bits(val : Int32, n : Int32) : Nil
      return if n == 0
      if @bit_pos + n > @total_bits
        raise Error.new("AC-3 bitstream writer overflow (need #{n} bits, have #{bits_remaining})")
      end

      remaining = n
      while remaining > 0
        byte_idx = @bit_pos >> 3
        bit_offset = @bit_pos & 7
        avail = 8 - bit_offset
        take = remaining < avail ? remaining : avail
        shift_src = remaining - take
        mask = (1 << take) - 1
        chunk = ((val >> shift_src) & mask).to_u8
        shift_dst = avail - take
        @data[byte_idx] = @data[byte_idx] | (chunk << shift_dst)
        @bit_pos += take
        remaining -= take
      end
    end

    def zero_pad_to(target_bit : Int32) : Nil
      if target_bit < @bit_pos || target_bit > @total_bits
        raise Error.new("Invalid zero_pad_to target #{target_bit} (current #{@bit_pos}, total #{@total_bits})")
      end
      @bit_pos = target_bit
    end
  end
end
