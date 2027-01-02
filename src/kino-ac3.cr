module Kino::AC3
  class Error < Exception
  end

  record Decoded,
    samples : Slice(Float32),
    sample_rate : Int32,
    channels : Int32,
    source_channels : Int32 do
    def frames : Int32
      @channels > 0 ? @samples.size // @channels : 0
    end
  end

  def self.decode(io : IO, *, downmix_stereo : Bool = true) : Decoded
    decoder = Decoder.new(io, downmix_stereo: downmix_stereo)
    channels = decoder.channels
    sample_rate = decoder.sample_rate
    source_channels = decoder.source_channels

    result = Array(Float32).new
    buf = Slice(Float32).new(1536 * channels, 0.0_f32)
    loop do
      frames = decoder.read(buf)
      break if frames == 0
      n = frames * channels
      i = 0
      while i < n
        result << buf[i]
        i += 1
      end
    end

    samples = Slice(Float32).new(result.size) { |idx| result[idx] }
    Decoded.new(samples, sample_rate, channels, source_channels)
  end

  def self.decode(data : Bytes, *, downmix_stereo : Bool = true) : Decoded
    decode(IO::Memory.new(data), downmix_stereo: downmix_stereo)
  end

  # Encodes interleaved `Float32` PCM samples into *io* as an ATSC A/52 AC-3 bitstream.
  def self.encode(
    io : IO,
    samples : Slice(Float32),
    *,
    sample_rate : Int32 = 48_000,
    channels : Int32 = 2,
    bitrate : Int32? = nil,
  ) : Nil
    Encoder.open(io, sample_rate: sample_rate, channels: channels, bitrate: bitrate) do |enc|
      enc.write_interleaved(samples)
    end
  end

  # Encodes interleaved `Float32` PCM samples into an ATSC A/52 AC-3 bitstream `Bytes`.
  def self.encode(
    samples : Slice(Float32),
    *,
    sample_rate : Int32 = 48_000,
    channels : Int32 = 2,
    bitrate : Int32? = nil,
  ) : Bytes
    io = IO::Memory.new
    encode(io, samples, sample_rate: sample_rate, channels: channels, bitrate: bitrate)
    io.to_slice
  end
end

require "./kino-ac3/bitstream"
require "./kino-ac3/tables"
require "./kino-ac3/imdct"
require "./kino-ac3/bit_allocation"
require "./kino-ac3/frame_decoder"
require "./kino-ac3/decoder"
require "./kino-ac3/encoder"
