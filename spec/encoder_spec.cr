require "./spec_helper"

private def enc_ffmpeg_available? : Bool
  Process.run("which", ["ffmpeg"]).success?
end

private def enc_ffmpeg_decode(ac3 : Bytes) : {Slice(Float32), String}
  stdout = IO::Memory.new
  stderr = IO::Memory.new
  status = Process.run(
    "ffmpeg",
    ["-v", "warning", "-f", "ac3", "-i", "pipe:0", "-f", "f32le", "pipe:1"],
    input: IO::Memory.new(ac3),
    output: stdout,
    error: stderr,
  )
  unless status.success?
    raise "ffmpeg failed (#{status.exit_code}): #{stderr}"
  end
  bytes = stdout.to_slice
  samples = Slice(Float32).new(bytes.size // 4) do |i|
    IO::ByteFormat::LittleEndian.decode(Float32, bytes[i * 4, 4])
  end
  {samples, stderr.to_s}
end

# Computes Pearson correlation and SNR (dB) for a single channel accounting for
# the 256-sample AC-3 MDCT overlap-add latency.
private def channel_corr_and_snr(
  orig : Slice(Float32),
  dec : Slice(Float32),
  channels : Int32,
  ch_idx : Int32,
  *,
  latency : Int32 = 256,
  margin : Int32 = 512,
) : {Float64, Float64}
  orig_frames = orig.size // channels
  dec_frames = dec.size // channels
  start = margin
  stop = Math.min(orig_frames, dec_frames - latency) - margin
  raise "Signal too short for comparison" if stop <= start

  sig_power = 0.0
  err_power = 0.0
  sum_a = 0.0
  sum_b = 0.0
  n = stop - start

  i = start
  while i < stop
    a = orig[i * channels + ch_idx].to_f64
    b = dec[(i + latency) * channels + ch_idx].to_f64
    sig_power += a * a
    err_power += (a - b) * (a - b)
    sum_a += a
    sum_b += b
    i += 1
  end

  mean_a = sum_a / n
  mean_b = sum_b / n
  num = 0.0
  den_a = 0.0
  den_b = 0.0

  i = start
  while i < stop
    da = orig[i * channels + ch_idx].to_f64 - mean_a
    db = dec[(i + latency) * channels + ch_idx].to_f64 - mean_b
    num += da * db
    den_a += da * da
    den_b += db * db
    i += 1
  end

  corr = (den_a == 0.0 || den_b == 0.0) ? 0.0 : (num / Math.sqrt(den_a * den_b))
  snr = err_power > 0.0 ? 10.0 * Math.log10(sig_power / err_power) : 999.0
  {corr, snr}
end

describe Kino::AC3::Encoder do
  it "achieves machine-precision round-trip for 512-point KBD MDCT <-> IMDCT" do
    mdct = Kino::AC3::IMDCT.new
    imdct = Kino::AC3::IMDCT.new

    enc_delay = Array(Float64).new(256, 0.0)
    dec_delay = Array(Float64).new(256, 0.0)
    coeffs = Array(Float64).new(256, 0.0)
    blk_in = Array(Float64).new(256, 0.0)
    blk_out = Array(Float64).new(256, 0.0)

    total_blocks = 8
    orig = Array(Float64).new(total_blocks * 256) do |i|
      0.5 * Math.sin(2.0 * Math::PI * 440.0 * i / 48000.0) +
        0.3 * Math.cos(2.0 * Math::PI * 1760.0 * i / 48000.0)
    end
    recon = Array(Float64).new(total_blocks * 256, 0.0)

    total_blocks.times do |b|
      256.times { |i| blk_in[i] = orig[b * 256 + i] }
      mdct.mdct_512(blk_in.to_unsafe, enc_delay.to_unsafe, coeffs.to_unsafe)
      imdct.imdct_512(coeffs.to_unsafe, dec_delay.to_unsafe, blk_out.to_unsafe)
      256.times { |i| recon[b * 256 + i] = blk_out[i] }
    end

    # After the 256-sample overlap latency, reconstruction matches orig to ~1e-15
    max_err = 0.0
    (256...(total_blocks * 256)).each do |i|
      err = (recon[i] - orig[i - 256]).abs
      max_err = err if err > max_err
    end
    max_err.should be < 1e-12
  end

  it "validates configuration parameters and snaps bitrates to nearest A/52 frmsizecod" do
    enc_mono = Kino::AC3::Encoder.new(sample_rate: 48_000, channels: 1)
    enc_mono.bitrate.should eq(96_000)
    enc_mono.acmod.should eq(1)
    enc_mono.lfeon?.should be_false

    enc_stereo = Kino::AC3::Encoder.new(sample_rate: 44_100, channels: 2)
    enc_stereo.bitrate.should eq(192_000)
    enc_stereo.acmod.should eq(2)
    enc_stereo.fscod.should eq(1)

    enc_snap = Kino::AC3::Encoder.new(sample_rate: 48_000, channels: 2, bitrate: 185_000)
    enc_snap.bitrate.should eq(192_000)

    enc_51 = Kino::AC3::Encoder.new(sample_rate: 48_000, channels: 6)
    enc_51.bitrate.should eq(384_000)
    enc_51.acmod.should eq(7)
    enc_51.lfeon?.should be_true

    expect_raises(ArgumentError, /sample rate/) do
      Kino::AC3::Encoder.new(sample_rate: 22_050, channels: 2)
    end
    expect_raises(ArgumentError, /channel count/) do
      Kino::AC3::Encoder.new(sample_rate: 48_000, channels: 7)
    end
    expect_raises(ArgumentError, /bitrate/) do
      Kino::AC3::Encoder.new(sample_rate: 48_000, channels: 2, bitrate: 0)
    end
  end

  it "produces valid syncword, headers, and exact CRC-16-IBM (crc1 and crc2) across sample rates" do
    [48_000, 44_100, 32_000].each do |sr|
      [96_000, 192_000, 384_000].each do |br|
        pcm = Slice(Float32).new(1536 * 2) do |i|
          (0.5 * Math.sin(2.0 * Math::PI * 440.0 * (i // 2) / sr)).to_f32
        end
        enc = Kino::AC3::Encoder.new(sample_rate: sr, channels: 2, bitrate: br)
        frame = enc.encode_frame(pcm)

        frame.size.should eq(enc.frame_bytes)
        frame[0].should eq(0x0B_u8)
        frame[1].should eq(0x77_u8)

        info = Kino::AC3::FrameDecoder.parse_header(frame)
        info.eac3?.should be_false
        info.sample_rate.should eq(sr)
        info.bitrate.should eq(br)
        info.acmod.should eq(2)
        info.frame_bytes.should eq(frame.size)

        # Verify ATSC A/52 crc1 (first 5/8 of frame) and crc2 (entire frame after syncword)
        frame_words = frame.size // 2
        crc1_bytes = ((frame_words >> 1) + (frame_words >> 3)) * 2
        Kino::AC3::Tables.crc16(frame[2, crc1_bytes - 2]).should eq(0_u16)
        Kino::AC3::Tables.crc16(frame[2, frame.size - 2]).should eq(0_u16)
      end
    end
  end

  it "supports Encoder.open, streaming write_interleaved, finish/close, and IO/Bytes overloads" do
    pcm = Slice(Float32).new(4000 * 2) do |idx|
      i = idx // 2
      (0.5 * Math.sin(2.0 * Math::PI * 440.0 * i / 48_000.0)).to_f32
    end

    # One-shot Bytes overload
    bytes_one_shot = Kino::AC3.encode(pcm, sample_rate: 48_000, channels: 2)

    # One-shot IO overload
    io_one_shot = IO::Memory.new
    Kino::AC3.encode(io_one_shot, pcm, sample_rate: 48_000, channels: 2)
    io_one_shot.to_slice.should eq(bytes_one_shot)

    # Block-scoped Encoder.open with arbitrary chunked writes (non-multiple of 1536)
    io_stream = IO::Memory.new
    Kino::AC3::Encoder.open(io_stream, sample_rate: 48_000, channels: 2) do |enc|
      pos = 0
      while pos < pcm.size
        chunk_len = Math.min(350 * 2, pcm.size - pos)
        enc.write_interleaved(pcm[pos, chunk_len])
        pos += chunk_len
      end
    end
    io_stream.to_slice.should eq(bytes_one_shot)

    # 4000 PCM frames -> ceil(4000 / 1536) = 3 AC-3 frames
    enc_meta = Kino::AC3::Encoder.new(sample_rate: 48_000, channels: 2)
    bytes_one_shot.size.should eq(3 * enc_meta.frame_bytes)

    # Empty input produces empty Bytes
    Kino::AC3.encode(Slice(Float32).empty, sample_rate: 48_000, channels: 2).size.should eq(0)

    # Writing after close/finish raises
    io_closed = IO::Memory.new
    enc = Kino::AC3::Encoder.new(io_closed, sample_rate: 48_000, channels: 1)
    enc.close
    enc.finished?.should be_true
    expect_raises(Kino::AC3::Error, /already finished/) do
      enc.write_interleaved(Slice(Float32).new(16, 0.0_f32))
    end
  end

  it "round-trips silence to exact zero with Kino::AC3::Decoder" do
    [1, 2].each do |ch|
      pcm = Slice(Float32).new(1536 * 3 * ch, 0.0_f32)
      ac3 = Kino::AC3.encode(pcm, sample_rate: 48_000, channels: ch)
      dec = Kino::AC3.decode(ac3, downmix_stereo: false)
      dec.channels.should eq(ch)
      dec.frames.should eq(1536 * 3)
      dec.samples.max_of(&.abs).should be < 1e-6_f32
    end
  end

  it "round-trips mono 440 Hz sine wave across 48/44.1/32 kHz with Kino::AC3::Decoder (> 0.99 corr, > 30 dB SNR)" do
    [48_000, 44_100, 32_000].each do |sr|
      n = 1536 * 8
      pcm = Slice(Float32).new(n) { |i| (0.5 * Math.sin(2.0 * Math::PI * 440.0 * i / sr)).to_f32 }
      ac3 = Kino::AC3.encode(pcm, sample_rate: sr, channels: 1)

      dec = Kino::AC3.decode(ac3, downmix_stereo: false)
      dec.sample_rate.should eq(sr)
      dec.channels.should eq(1)
      dec.frames.should eq(n)

      corr, snr = channel_corr_and_snr(pcm, dec.samples, 1, 0)
      corr.should be > 0.99
      snr.should be > 30.0
    end
  end

  it "round-trips stereo dual-tone (L 440 Hz, R 880 Hz) across 48/44.1/32 kHz with Kino::AC3::Decoder" do
    [48_000, 44_100, 32_000].each do |sr|
      n = 1536 * 8
      pcm = Slice(Float32).new(n * 2) do |idx|
        i = idx // 2
        freq = idx.even? ? 440.0 : 880.0
        (0.5 * Math.sin(2.0 * Math::PI * freq * i / sr)).to_f32
      end
      ac3 = Kino::AC3.encode(pcm, sample_rate: sr, channels: 2)

      dec = Kino::AC3.decode(ac3, downmix_stereo: false)
      dec.sample_rate.should eq(sr)
      dec.channels.should eq(2)
      dec.frames.should eq(n)

      corr_l, snr_l = channel_corr_and_snr(pcm, dec.samples, 2, 0)
      corr_r, snr_r = channel_corr_and_snr(pcm, dec.samples, 2, 1)
      corr_l.should be > 0.99
      corr_r.should be > 0.99
      snr_l.should be > 30.0
      snr_r.should be > 30.0
    end
  end

  if enc_ffmpeg_available?
    describe "FFmpeg interoperability" do
      it "decodes silence (mono & stereo) in ffmpeg with zero warnings" do
        [1, 2].each do |ch|
          pcm = Slice(Float32).new(1536 * 3 * ch, 0.0_f32)
          ac3 = Kino::AC3.encode(pcm, sample_rate: 48_000, channels: ch)
          ref, stderr = enc_ffmpeg_decode(ac3)
          stderr.should eq("")
          ref.size.should eq(pcm.size)
          ref.max_of(&.abs).should be < 1e-6_f32
        end
      end

      it "decodes mono 440 Hz sine wave (48/44.1/32 kHz) in ffmpeg with zero warnings, > 0.99 corr, > 30 dB SNR" do
        [48_000, 44_100, 32_000].each do |sr|
          n = 1536 * 8
          pcm = Slice(Float32).new(n) { |i| (0.5 * Math.sin(2.0 * Math::PI * 440.0 * i / sr)).to_f32 }
          ac3 = Kino::AC3.encode(pcm, sample_rate: sr, channels: 1)

          ref, stderr = enc_ffmpeg_decode(ac3)
          stderr.should eq("")
          ref.size.should eq(n)

          corr, snr = channel_corr_and_snr(pcm, ref, 1, 0)
          corr.should be > 0.99
          snr.should be > 30.0
        end
      end

      it "decodes stereo dual-tone L=440Hz / R=880Hz (48/44.1/32 kHz) in ffmpeg with zero warnings, > 0.99 corr, > 30 dB SNR" do
        [48_000, 44_100, 32_000].each do |sr|
          n = 1536 * 8
          pcm = Slice(Float32).new(n * 2) do |idx|
            i = idx // 2
            freq = idx.even? ? 440.0 : 880.0
            (0.5 * Math.sin(2.0 * Math::PI * freq * i / sr)).to_f32
          end
          ac3 = Kino::AC3.encode(pcm, sample_rate: sr, channels: 2)

          ref, stderr = enc_ffmpeg_decode(ac3)
          stderr.should eq("")
          ref.size.should eq(n * 2)

          corr_l, snr_l = channel_corr_and_snr(pcm, ref, 2, 0)
          corr_r, snr_r = channel_corr_and_snr(pcm, ref, 2, 1)
          corr_l.should be > 0.99
          corr_r.should be > 0.99
          snr_l.should be > 30.0
          snr_r.should be > 30.0
        end
      end

      it "decodes multi-frame stereo frequency sweep in ffmpeg and Kino::AC3::Decoder with zero warnings, > 0.99 corr, > 30 dB SNR" do
        sr = 48_000
        n = 1536 * 12
        dur = n.to_f64 / sr
        pcm = Slice(Float32).new(n * 2) do |idx|
          i = idx // 2
          t = i.to_f64 / sr
          phase = 2.0 * Math::PI * (200.0 * t + 0.5 * (3800.0 / dur) * t * t)
          (0.5 * Math.sin(idx.even? ? phase : phase * 1.25)).to_f32
        end

        ac3 = Kino::AC3.encode(pcm, sample_rate: sr, channels: 2, bitrate: 192_000)

        dec_k = Kino::AC3.decode(ac3, downmix_stereo: false)
        dec_f, stderr = enc_ffmpeg_decode(ac3)
        stderr.should eq("")
        dec_f.size.should eq(n * 2)

        2.times do |ch|
          ck, sk = channel_corr_and_snr(pcm, dec_k.samples, 2, ch)
          cf, sf = channel_corr_and_snr(pcm, dec_f, 2, ch)
          ck.should be > 0.99
          sk.should be > 30.0
          cf.should be > 0.99
          sf.should be > 30.0
        end
      end

      it "decodes 5.1 multichannel (6ch) in ffmpeg and Kino::AC3::Decoder with zero warnings, > 0.99 corr, > 30 dB SNR" do
        sr = 48_000
        n = 1536 * 8
        freqs = [330.0, 440.0, 550.0, 60.0, 660.0, 770.0]
        pcm = Slice(Float32).new(n * 6) do |idx|
          i = idx // 6
          ch = idx % 6
          (0.4 * Math.sin(2.0 * Math::PI * freqs[ch] * i / sr)).to_f32
        end

        ac3 = Kino::AC3.encode(pcm, sample_rate: sr, channels: 6, bitrate: 384_000)

        dec_k = Kino::AC3.decode(ac3, downmix_stereo: false)
        dec_f, stderr = enc_ffmpeg_decode(ac3)
        stderr.should eq("")
        dec_k.channels.should eq(6)
        dec_f.size.should eq(n * 6)

        6.times do |ch|
          ck, sk = channel_corr_and_snr(pcm, dec_k.samples, 6, ch)
          cf, sf = channel_corr_and_snr(pcm, dec_f, 6, ch)
          ck.should be > 0.99
          sk.should be > 30.0
          cf.should be > 0.99
          sf.should be > 30.0
        end
      end
    end
  end
end
