require "./spec_helper"

private def ffmpeg_available? : Bool
  Process.run("which", ["ffmpeg"]).success?
end

private def run_ffmpeg(args : Array(String)) : Bytes
  stdout = IO::Memory.new
  stderr = IO::Memory.new
  status = Process.run("ffmpeg", args, output: stdout, error: stderr)
  unless status.success?
    raise "ffmpeg failed (#{status.exit_code}): #{stderr.to_s}"
  end
  stdout.to_slice
end

private def bytes_to_f32(bytes : Bytes) : Slice(Float32)
  count = bytes.size // 4
  Slice(Float32).new(count) do |i|
    IO::ByteFormat::LittleEndian.decode(Float32, bytes[i * 4, 4])
  end
end

# Computes Pearson correlation between two equal-length Float32 slices.
private def correlation(a : Slice(Float32), b : Slice(Float32)) : Float64
  n = Math.min(a.size, b.size)
  return 0.0 if n == 0

  sum_a = 0.0
  sum_b = 0.0
  n.times do |i|
    sum_a += a[i].to_f64
    sum_b += b[i].to_f64
  end
  mean_a = sum_a / n
  mean_b = sum_b / n

  num = 0.0
  den_a = 0.0
  den_b = 0.0
  n.times do |i|
    da = a[i].to_f64 - mean_a
    db = b[i].to_f64 - mean_b
    num += da * db
    den_a += da * da
    den_b += db * db
  end
  return 0.0 if den_a == 0.0 || den_b == 0.0
  num / Math.sqrt(den_a * den_b)
end

describe Kino::AC3 do
  it "rejects invalid sync words and truncated frames" do
    expect_raises(Kino::AC3::Error, /too short/) do
      Kino::AC3::FrameDecoder.parse_header(Bytes[0x0B, 0x77, 0x00])
    end

    expect_raises(Kino::AC3::Error, /Invalid AC-3 sync word/) do
      Kino::AC3::FrameDecoder.parse_header(Bytes[0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
    end

    expect_raises(Kino::AC3::Error, /Not a valid AC-3 stream/) do
      Kino::AC3::Decoder.new(IO::Memory.new(Bytes.new(32, 0_u8)))
    end
  end

  if ffmpeg_available?
    it "decodes ffmpeg-encoded mono AC-3 with > 0.98 waveform correlation" do
      ac3 = run_ffmpeg([
        "-v", "error",
        "-f", "lavfi", "-i", "sine=frequency=440:sample_rate=48000:duration=0.5",
        "-c:a", "ac3", "-b:a", "96k", "-f", "ac3", "pipe:1",
      ])

      ref_bytes = IO::Memory.new
      stderr = IO::Memory.new
      status = Process.run(
        "ffmpeg",
        ["-v", "error", "-drc_scale", "0", "-f", "ac3", "-i", "pipe:0", "-f", "f32le", "pipe:1"],
        input: IO::Memory.new(ac3),
        output: ref_bytes,
        error: stderr,
      )
      status.success?.should be_true
      ref = bytes_to_f32(ref_bytes.to_slice)

      decoded = Kino::AC3.decode(ac3, downmix_stereo: false)
      decoded.sample_rate.should eq(48000)
      decoded.channels.should eq(1)
      decoded.source_channels.should eq(1)
      decoded.frames.should eq(ref.size)

      corr = correlation(decoded.samples, ref)
      corr.should be > 0.98
    end

    it "decodes ffmpeg-encoded stereo AC-3 (48 kHz, 44.1 kHz, 32 kHz) with > 0.98 correlation" do
      [48000, 44100, 32000].each do |sr|
        ac3 = run_ffmpeg([
          "-v", "error",
          "-f", "lavfi", "-i", "sine=frequency=440:sample_rate=#{sr}:duration=0.5",
          "-f", "lavfi", "-i", "sine=frequency=660:sample_rate=#{sr}:duration=0.5",
          "-filter_complex", "[0:a][1:a]amerge=inputs=2[a]",
          "-map", "[a]",
          "-c:a", "ac3", "-b:a", "192k", "-f", "ac3", "pipe:1",
        ])

        ref_bytes = IO::Memory.new
        status = Process.run(
          "ffmpeg",
          ["-v", "error", "-drc_scale", "0", "-f", "ac3", "-i", "pipe:0", "-f", "f32le", "pipe:1"],
          input: IO::Memory.new(ac3),
          output: ref_bytes,
          error: IO::Memory.new,
        )
        status.success?.should be_true
        ref = bytes_to_f32(ref_bytes.to_slice)

        decoded = Kino::AC3.decode(ac3, downmix_stereo: true)
        decoded.sample_rate.should eq(sr)
        decoded.channels.should eq(2)
        decoded.source_channels.should eq(2)
        decoded.samples.size.should eq(ref.size)

        corr = correlation(decoded.samples, ref)
        corr.should be > 0.98
      end
    end

    it "decodes ffmpeg-encoded stereo AC-3 with transients (short blocks & coupling) with > 0.98 correlation" do
      # Sharp transient bursts + multi-tone signal that exercises coupling, rematrixing, and short blocks (blksw=1)
      ac3 = run_ffmpeg([
        "-v", "error",
        "-f", "lavfi", "-i", "aevalsrc='0.4*sin(2*PI*440*t)+0.4*sin(2*PI*3500*t)*gt(mod(t\\,0.1)\\,0.05)|0.4*sin(2*PI*550*t)+0.4*sin(2*PI*4200*t)*lt(mod(t\\,0.1)\\,0.05)':s=48000:d=0.6",
        "-c:a", "ac3", "-b:a", "128k", "-f", "ac3", "pipe:1",
      ])

      ref_bytes = IO::Memory.new
      status = Process.run(
        "ffmpeg",
        ["-v", "error", "-drc_scale", "0", "-f", "ac3", "-i", "pipe:0", "-f", "f32le", "pipe:1"],
        input: IO::Memory.new(ac3),
        output: ref_bytes,
        error: IO::Memory.new,
      )
      status.success?.should be_true
      ref = bytes_to_f32(ref_bytes.to_slice)

      decoded = Kino::AC3.decode(ac3, downmix_stereo: true)
      decoded.samples.size.should eq(ref.size)

      corr = correlation(decoded.samples, ref)
      corr.should be > 0.98
    end

    it "decodes ffmpeg-encoded 5.1 AC-3 (native 6-ch & stereo downmix) with > 0.98 correlation" do
      ac3 = run_ffmpeg([
        "-v", "error",
        "-f", "lavfi", "-i", "aevalsrc=0.4*sin(2*PI*330*t)|0.4*sin(2*PI*440*t)|0.4*sin(2*PI*550*t)|0.4*sin(2*PI*60*t)|0.3*sin(2*PI*660*t)|0.3*sin(2*PI*770*t):s=48000:d=0.5:c=5.1",
        "-c:a", "ac3", "-b:a", "384k", "-f", "ac3", "pipe:1",
      ])

      # 1. Native 6-channel comparison
      ref6_bytes = IO::Memory.new
      status = Process.run(
        "ffmpeg",
        ["-v", "error", "-drc_scale", "0", "-f", "ac3", "-i", "pipe:0", "-f", "f32le", "pipe:1"],
        input: IO::Memory.new(ac3),
        output: ref6_bytes,
        error: IO::Memory.new,
      )
      status.success?.should be_true
      ref6 = bytes_to_f32(ref6_bytes.to_slice)

      dec6 = Kino::AC3.decode(ac3, downmix_stereo: false)
      dec6.sample_rate.should eq(48000)
      dec6.channels.should eq(6)
      dec6.source_channels.should eq(6)
      dec6.samples.size.should eq(ref6.size)

      corr6 = correlation(dec6.samples, ref6)
      corr6.should be > 0.98

      # 2. Stereo downmix comparison against ffmpeg -ac 2
      ref2_bytes = IO::Memory.new
      status2 = Process.run(
        "ffmpeg",
        ["-v", "error", "-drc_scale", "0", "-f", "ac3", "-i", "pipe:0", "-ac", "2", "-f", "f32le", "pipe:1"],
        input: IO::Memory.new(ac3),
        output: ref2_bytes,
        error: IO::Memory.new,
      )
      status2.success?.should be_true
      ref2 = bytes_to_f32(ref2_bytes.to_slice)

      dec2 = Kino::AC3.decode(ac3, downmix_stereo: true)
      dec2.channels.should eq(2)
      dec2.source_channels.should eq(6)
      dec2.samples.size.should eq(ref2.size)

      corr2 = correlation(dec2.samples, ref2)
      corr2.should be > 0.98
    end

    it "supports streaming Decoder#read and #seek" do
      ac3 = run_ffmpeg([
        "-v", "error",
        "-f", "lavfi", "-i", "sine=frequency=440:sample_rate=48000:duration=0.3",
        "-ac", "2", "-c:a", "ac3", "-b:a", "192k", "-f", "ac3", "pipe:1",
      ])

      full = Kino::AC3.decode(ac3, downmix_stereo: true)

      dec = Kino::AC3::Decoder.new(IO::Memory.new(ac3), downmix_stereo: true)
      dec.sample_rate.should eq(48000)
      dec.channels.should eq(2)
      dec.source_channels.should eq(2)
      dec.current_frame.should eq(0_i64)

      # Partial chunk reads
      chunk = Slice(Float32).new(500 * 2, 0.0_f32)
      got = dec.read(chunk)
      got.should eq(500)
      dec.current_frame.should eq(500_i64)
      chunk.should eq(full.samples[0, 1000])

      # Seek to an arbitrary frame
      dec.seek(2000_i64)
      dec.current_frame.should eq(2000_i64)
      after = Slice(Float32).new(300 * 2, 0.0_f32)
      dec.read(after).should eq(300)
      dec.current_frame.should eq(2300_i64)
      after.should eq(full.samples[2000 * 2, 300 * 2])
    end

    bbb_path = "/Users/stephenbelanger/Movies/samples/bbb_sunflower_2160p_60fps_normal.mp4"
    if File.exists?(bbb_path)
      it "decodes Track 2 (5.1 AC-3) of bbb_sunflower_2160p_60fps_normal.mp4 with high correlation" do
        # Extract 5 seconds starting at 00:00:10 (rich 5.1 soundtrack)
        ac3 = run_ffmpeg([
          "-v", "error",
          "-ss", "10", "-t", "5",
          "-i", bbb_path,
          "-map", "0:a:1",
          "-c:a", "copy",
          "-f", "ac3", "pipe:1",
        ])

        ref_bytes = IO::Memory.new
        status = Process.run(
          "ffmpeg",
          ["-v", "error", "-f", "ac3", "-i", "pipe:0", "-ac", "2", "-f", "f32le", "pipe:1"],
          input: IO::Memory.new(ac3),
          output: ref_bytes,
          error: IO::Memory.new,
        )
        status.success?.should be_true
        ref = bytes_to_f32(ref_bytes.to_slice)

        dec = Kino::AC3.decode(ac3, downmix_stereo: true)
        dec.sample_rate.should eq(48000)
        dec.channels.should eq(2)
        dec.source_channels.should eq(6)
        dec.samples.size.should eq(ref.size)

        corr = correlation(dec.samples, ref)
        corr.should be > 0.98
      end
    end

    describe "E-AC-3 (Dolby Digital Plus)" do
      it "parses E-AC-3 header fields (bsid=16, strmtyp, substreamid, num_blocks, acmod, lfeon)" do
        eac3 = run_ffmpeg([
          "-v", "error",
          "-f", "lavfi", "-i", "sine=frequency=440:sample_rate=48000:duration=0.2",
          "-ac", "2", "-c:a", "eac3", "-b:a", "192k", "-f", "eac3", "pipe:1",
        ])

        info = Kino::AC3::FrameDecoder.parse_header(eac3)
        info.eac3?.should be_true
        info.bsid.should eq(16)
        info.strmtyp.should eq(0)
        info.substreamid.should eq(0)
        info.sample_rate.should eq(48000)
        info.acmod.should eq(2)
        info.lfeon.should be_false
        info.num_blocks.should eq(6)
        info.source_channels.should eq(2)
      end

      it "decodes ffmpeg-encoded mono E-AC-3 with > 0.98 waveform correlation" do
        eac3 = run_ffmpeg([
          "-v", "error",
          "-f", "lavfi", "-i", "sine=frequency=440:sample_rate=48000:duration=0.5",
          "-c:a", "eac3", "-b:a", "96k", "-f", "eac3", "pipe:1",
        ])

        ref_bytes = IO::Memory.new
        status = Process.run(
          "ffmpeg",
          ["-v", "error", "-drc_scale", "0", "-f", "eac3", "-i", "pipe:0", "-f", "f32le", "pipe:1"],
          input: IO::Memory.new(eac3),
          output: ref_bytes,
          error: IO::Memory.new,
        )
        status.success?.should be_true
        ref = bytes_to_f32(ref_bytes.to_slice)

        decoded = Kino::AC3.decode(eac3, downmix_stereo: false)
        decoded.sample_rate.should eq(48000)
        decoded.channels.should eq(1)
        decoded.source_channels.should eq(1)
        decoded.frames.should eq(ref.size)

        corr = correlation(decoded.samples, ref)
        corr.should be > 0.98
      end

      it "decodes ffmpeg-encoded stereo E-AC-3 (48 kHz, 44.1 kHz, 32 kHz) with > 0.98 correlation" do
        [48000, 44100, 32000].each do |sr|
          eac3 = run_ffmpeg([
            "-v", "error",
            "-f", "lavfi", "-i", "sine=frequency=440:sample_rate=#{sr}:duration=0.5",
            "-f", "lavfi", "-i", "sine=frequency=660:sample_rate=#{sr}:duration=0.5",
            "-filter_complex", "[0:a][1:a]amerge=inputs=2[a]",
            "-map", "[a]",
            "-c:a", "eac3", "-b:a", "192k", "-f", "eac3", "pipe:1",
          ])

          ref_bytes = IO::Memory.new
          status = Process.run(
            "ffmpeg",
            ["-v", "error", "-drc_scale", "0", "-f", "eac3", "-i", "pipe:0", "-f", "f32le", "pipe:1"],
            input: IO::Memory.new(eac3),
            output: ref_bytes,
            error: IO::Memory.new,
          )
          status.success?.should be_true
          ref = bytes_to_f32(ref_bytes.to_slice)

          decoded = Kino::AC3.decode(eac3, downmix_stereo: true)
          decoded.sample_rate.should eq(sr)
          decoded.channels.should eq(2)
          decoded.source_channels.should eq(2)
          decoded.samples.size.should eq(ref.size)

          corr = correlation(decoded.samples, ref)
          corr.should be > 0.98
        end
      end

      it "decodes ffmpeg-encoded 5.1 E-AC-3 (native 6-ch & stereo downmix) with > 0.98 correlation" do
        eac3 = run_ffmpeg([
          "-v", "error",
          "-f", "lavfi", "-i", "aevalsrc=0.4*sin(2*PI*330*t)|0.4*sin(2*PI*440*t)|0.4*sin(2*PI*550*t)|0.4*sin(2*PI*60*t)|0.3*sin(2*PI*660*t)|0.3*sin(2*PI*770*t):s=48000:d=0.5:c=5.1",
          "-c:a", "eac3", "-b:a", "384k", "-f", "eac3", "pipe:1",
        ])

        ref6_bytes = IO::Memory.new
        status = Process.run(
          "ffmpeg",
          ["-v", "error", "-drc_scale", "0", "-f", "eac3", "-i", "pipe:0", "-f", "f32le", "pipe:1"],
          input: IO::Memory.new(eac3),
          output: ref6_bytes,
          error: IO::Memory.new,
        )
        status.success?.should be_true
        ref6 = bytes_to_f32(ref6_bytes.to_slice)

        dec6 = Kino::AC3.decode(eac3, downmix_stereo: false)
        dec6.sample_rate.should eq(48000)
        dec6.channels.should eq(6)
        dec6.source_channels.should eq(6)
        dec6.samples.size.should eq(ref6.size)

        corr6 = correlation(dec6.samples, ref6)
        corr6.should be > 0.98

        ref2_bytes = IO::Memory.new
        status2 = Process.run(
          "ffmpeg",
          ["-v", "error", "-drc_scale", "0", "-f", "eac3", "-i", "pipe:0", "-ac", "2", "-f", "f32le", "pipe:1"],
          input: IO::Memory.new(eac3),
          output: ref2_bytes,
          error: IO::Memory.new,
        )
        status2.success?.should be_true
        ref2 = bytes_to_f32(ref2_bytes.to_slice)

        dec2 = Kino::AC3.decode(eac3, downmix_stereo: true)
        dec2.channels.should eq(2)
        dec2.source_channels.should eq(6)
        dec2.samples.size.should eq(ref2.size)

        corr2 = correlation(dec2.samples, ref2)
        corr2.should be > 0.98
      end

      it "supports streaming Decoder#read and #seek on E-AC-3" do
        eac3 = run_ffmpeg([
          "-v", "error",
          "-f", "lavfi", "-i", "sine=frequency=440:sample_rate=48000:duration=0.3",
          "-ac", "2", "-c:a", "eac3", "-b:a", "192k", "-f", "eac3", "pipe:1",
        ])

        full = Kino::AC3.decode(eac3, downmix_stereo: true)

        dec = Kino::AC3::Decoder.new(IO::Memory.new(eac3), downmix_stereo: true)
        dec.eac3?.should be_true
        dec.sample_rate.should eq(48000)
        dec.channels.should eq(2)

        chunk = Slice(Float32).new(500 * 2, 0.0_f32)
        dec.read(chunk).should eq(500)
        chunk.should eq(full.samples[0, 1000])

        dec.seek(2000_i64)
        dec.current_frame.should eq(2000_i64)
        after = Slice(Float32).new(300 * 2, 0.0_f32)
        dec.read(after).should eq(300)
        after.should eq(full.samples[2000 * 2, 300 * 2])
      end
    end
  end
end
