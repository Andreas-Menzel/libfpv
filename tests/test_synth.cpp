// libfpv - the drone sound heard from the pilot: a moving drone's Doppler
// shift must be steady although the host updates the hearing only once a
// frame (a staircase of travel times), the bug heard as a wobbly drone.
// And the two ears: a drone to one side is louder and earlier on that side,
// behind the head it is duller, and moving it around never clicks.
// SPDX-License-Identifier: GPL-3.0-or-later
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "audio/synth.h"

using namespace fpv;

static int g_failures = 0;
#define CHECK(cond, ...)                                       \
    do {                                                       \
        if (!(cond)) {                                         \
            std::printf("  FAIL %s:%d: ", __FILE__, __LINE__); \
            std::printf(__VA_ARGS__);                          \
            std::printf("\n");                                 \
            g_failures++;                                      \
        }                                                      \
    } while (0)

// A drone receding at `speed` m/s from 30 m, the hearing set at `fps`; only
// the beacon tone (1760 Hz) plays. Returns the pitch of every 8 cycles.
static std::vector<double> pitches(float speed, float fps, double &expected) {
    const uint32_t rate = 44100, block = 512;
    const float c = 343.0f;
    AudioSynth synth;
    synth.configure(rate, 1);
    synth.setVolume(1.0f, 1.0f, 1.0f);
    AudioParams p;
    p.beeper = p.motorBeep = true;  // the beeper switch: the ESCs' 1760 Hz tone
    p.hearing.fromPilot = 1;
    p.hearing.gain = 1;
    std::vector<float> out;
    std::vector<float> buf(block);
    double t = 0, nextUpdate = 0;
    while (t < 3.0) {
        if (t >= nextUpdate) {  // the host's frame
            float r = 30.0f + speed * (float)nextUpdate;
            p.hearing.delay = r / (c + speed);
            synth.setParams(p);
            nextUpdate += 1.0 / fps;
        }
        synth.read(buf.data(), block);
        out.insert(out.end(), buf.begin(), buf.end());
        t += (double)block / rate;
    }
    expected = 1760.0 * c / (c + speed);
    std::vector<double> crossings;  // upward zero crossings, interpolated
    for (size_t i = (size_t)(0.5 * rate); i + 1 < out.size(); i++)
        if (out[i] < 0 && out[i + 1] >= 0) crossings.push_back(i + out[i] / (out[i] - out[i + 1]));
    std::vector<double> f;
    for (size_t i = 8; i < crossings.size(); i += 8) f.push_back(8.0 * rate / (crossings[i] - crossings[i - 8]));
    return f;
}

// A drone heard from the pilot, 3.4 m away; `beacon` plays the 1760 Hz
// tone, otherwise the motors (broadband, for the ears' delay). Returns
// stereo frames from 0.5 s on (after the cross-fade from onboard).
static std::vector<float> ears(float pan, float front, bool beacon, float seconds = 1.5f, float panAfter = 2,
                               float frontAfter = 2, float reverb = 0) {
    const uint32_t rate = 44100, block = 512;
    AudioSynth synth;
    synth.configure(rate, 2);
    synth.setVolume(1.0f, 1.0f, 1.0f);
    AudioParams p;
    if (beacon) {
        p.beeper = p.motorBeep = true;
    } else {
        for (int m = 0; m < 4; m++) p.rpm[m] = 18000 + 700 * m, p.load[m] = 0.5f;
    }
    p.hearing.fromPilot = 1;
    p.hearing.gain = 0.5f;
    p.hearing.delay = 0.01f;
    p.hearing.pan = pan;
    p.hearing.front = front;
    p.hearing.reverb = reverb;
    synth.setParams(p);
    std::vector<float> out, buf(block * 2);
    for (double t = 0; t < seconds; t += (double)block / rate) {
        if (panAfter <= 1 && t >= 1.0) {  // the drone jumps around the head at 1 s
            p.hearing.pan = panAfter;
            p.hearing.front = frontAfter;
            synth.setParams(p);
        }
        synth.read(buf.data(), block);
        if (t >= 0.5) out.insert(out.end(), buf.begin(), buf.end());
    }
    return out;
}

static double rms(const std::vector<float> &st, int ch) {
    double sum = 0;
    for (size_t i = ch; i < st.size(); i += 2) sum += (double)st[i] * st[i];
    return std::sqrt(sum / std::fmax(1.0, st.size() / 2.0));
}

static double db(double a, double b) { return 20 * std::log10(a / b); }

// How many samples the left channel lags the right one (cross-correlation peak).
static int lag(const std::vector<float> &st) {
    size_t n = st.size() / 2;
    int best = 0;
    double bestC = -1e30;
    for (int k = -60; k <= 60; k++) {
        double c = 0;
        for (size_t i = 60; i + 60 < n; i++) c += (double)st[2 * (i + k)] * st[2 * i + 1];
        if (c > bestC) bestC = c, best = k;
    }
    return best;
}

// The largest step between two samples of either channel.
static double maxStep(const std::vector<float> &st, size_t from, size_t to) {
    double m = 0;
    for (size_t i = std::max<size_t>(from, 1); i < std::min(to, st.size() / 2); i++)
        for (int c = 0; c < 2; c++) m = std::fmax(m, std::fabs(st[2 * i + c] - st[2 * (i - 1) + c]));
    return m;
}

static void testEars() {
    std::vector<float> centre = ears(0, 1, true), right = ears(1, 0, true), left = ears(-1, 0, true);
    double centreDiff = db(rms(centre, 1), rms(centre, 0));
    double rightDiff = db(rms(right, 1), rms(right, 0)), leftDiff = db(rms(left, 1), rms(left, 0));
    std::printf("ears: centre R-L %.2f dB, right %.1f dB, left %.1f dB\n", centreDiff, rightDiff, leftDiff);
    CHECK(std::fabs(centreDiff) < 0.1, "ahead is in the middle (%.2f dB)", centreDiff);
    CHECK(rightDiff > 8, "to the right is louder on the right (%.1f dB)", rightDiff);
    CHECK(std::fabs(rightDiff + leftDiff) < 0.1, "left mirrors right (%.1f vs %.1f dB)", leftDiff, rightDiff);
    // equal power: the drone is as loud to one side as ahead
    double power0 = rms(centre, 0) * rms(centre, 0) + rms(centre, 1) * rms(centre, 1);
    double power1 = rms(right, 0) * rms(right, 0) + rms(right, 1) * rms(right, 1);
    CHECK(std::fabs(10 * std::log10(power1 / power0)) < 2.0, "about as loud to the side (%.1f dB)",
          10 * std::log10(power1 / power0));

    // the room is in the middle too (it leaned 3-4 dB to the right)
    std::vector<float> room = ears(0, 1, false, 1.5f, 2, 2, 1.0f);
    double roomDiff = db(rms(room, 1), rms(room, 0));
    std::printf("ears: with the room R-L %.2f dB\n", roomDiff);
    CHECK(std::fabs(roomDiff) < 1.0, "the room is centred (%.2f dB)", roomDiff);

    // the interaural time difference: 0.66 ms (29 samples) to one side
    int lagCentre = lag(ears(0, 1, false)), lagRight = lag(ears(1, 0, false)), lagLeft = lag(ears(-1, 0, false));
    std::printf("ears: left lags right by %d (ahead), %d (right), %d (left) samples\n", lagCentre, lagRight, lagLeft);
    CHECK(lagCentre == 0, "no delay ahead (%d)", lagCentre);
    CHECK(lagRight >= 25 && lagRight <= 35, "the left ear later for a drone to the right (%d)", lagRight);
    CHECK(lagLeft <= -25 && lagLeft >= -35, "the right ear later for a drone to the left (%d)", lagLeft);

    // behind the head: quieter and duller than ahead
    std::vector<float> behind = ears(0, -1, false), ahead = ears(0, 1, false);
    double behindDb = db(rms(behind, 0), rms(ahead, 0));
    std::printf("ears: behind %.1f dB\n", behindDb);
    CHECK(behindDb < -1.5 && behindDb > -8, "behind is a little quieter (%.1f dB)", behindDb);

    // the drone jumping from the right to behind-left: no click, the
    // largest step stays that of the tone (2 pi 1760 / 44100 of its peak)
    std::vector<float> jump = ears(1, 0, true, 2.0f, -1, -0.5f);
    size_t at = (size_t)(0.5 * 44100);  // 1 s, from 0.5 s on
    double steady = maxStep(jump, 0, at - 512), moving = maxStep(jump, at - 512, at + 44100 / 2);
    std::printf("ears: largest step %.4f steady, %.4f while moving\n", steady, moving);
    CHECK(moving < steady * 1.15, "moving around the head doesn't click (%.4f vs %.4f)", moving, steady);
    // and it got there
    std::vector<float> tail(jump.end() - 44100 / 4 * 2, jump.end());
    CHECK(db(rms(tail, 1), rms(tail, 0)) < -8, "ends up on the left (%.1f dB)", db(rms(tail, 1), rms(tail, 0)));
}

// Wind noise alone (the motors stopped): `flow` m/s over the mic. Returns
// mono samples after the level has settled.
static std::vector<float> windNoise(float flow, float volume, float fromPilot, float cutoff = 1500) {
    const uint32_t rate = 44100, block = 512;
    AudioSynth synth;
    synth.configure(rate, 1);
    synth.setVolume(1.0f, 1.0f, volume);
    AudioParams p;
    p.airflow = flow;
    p.windNoise.cutoff = cutoff;
    p.windNoise.buffet = 0;  // steady, so levels compare
    p.hearing.fromPilot = fromPilot;
    p.hearing.gain = 1;
    p.hearing.delay = 0.01f;
    synth.setParams(p);
    std::vector<float> out, buf(block);
    for (double t = 0; t < 2.0; t += (double)block / rate) {
        synth.read(buf.data(), block);
        if (t >= 0.5) out.insert(out.end(), buf.begin(), buf.end());
    }
    return out;
}

static double monoRms(const std::vector<float> &x) {
    double sum = 0;
    for (float v : x) sum += (double)v * v;
    return std::sqrt(sum / std::fmax(1.0, (double)x.size()));
}

// The highs' share: the rms of the first difference against the rms
// (a crude high-pass: rises with the bandwidth).
static double brightness(const std::vector<float> &x) {
    double d = 0;
    for (size_t i = 1; i < x.size(); i++) d += (double)(x[i] - x[i - 1]) * (x[i] - x[i - 1]);
    return std::sqrt(d / x.size()) / monoRms(x);
}

static void testWindNoise() {
    double still = monoRms(windNoise(0, 1, 0));
    double slow = monoRms(windNoise(10, 1, 0)), fast = monoRms(windNoise(20, 1, 0));
    std::printf("wind noise: still %.5f, 10 m/s %.4f, 20 m/s %.4f (%+.1f dB per doubling)\n", still, slow, fast,
                db(fast, slow));
    CHECK(still < 1e-6, "silent in still air (%.6f)", still);
    CHECK(std::fabs(db(fast, slow) - 6.0) < 1.0, "6 dB per doubling of the flow (%+.1f dB)", db(fast, slow));
    double muted = monoRms(windNoise(20, 0, 0));
    CHECK(muted < 1e-6, "its volume mutes it (%.6f)", muted);
    double pilot = monoRms(windNoise(20, 1, 1));
    CHECK(pilot < fast * 0.01, "not heard from the pilot (%.1f dB under onboard)", db(fast, pilot));
    double dull = brightness(windNoise(20, 1, 0, 750)), bright = brightness(windNoise(20, 1, 0, 3000));
    CHECK(bright > dull * 1.5, "the mic's cutoff shapes it (%.3f vs %.3f)", bright, dull);
}

static void writeWav(const char *path, const std::vector<float> &all, uint32_t rate) {
    FILE *f = std::fopen(path, "wb");
    if (!f) return;
    uint32_t n = (uint32_t)all.size(), bytes = n * 2;
    auto u32 = [&](uint32_t v) { std::fwrite(&v, 4, 1, f); };
    auto u16 = [&](uint16_t v) { std::fwrite(&v, 2, 1, f); };
    std::fwrite("RIFF", 1, 4, f);
    u32(36 + bytes);
    std::fwrite("WAVEfmt ", 1, 8, f);
    u32(16), u16(1), u16(2), u32(rate), u32(rate * 4), u16(4), u16(16);
    std::fwrite("data", 1, 4, f);
    u32(bytes);
    for (float x : all) {
        int16_t v = (int16_t)std::lround(std::fmax(-1.0f, std::fmin(1.0f, x)) * 32767);
        std::fwrite(&v, 2, 1, f);
    }
    std::fclose(f);
    std::printf("wrote %s\n", path);
}

// The impact sound (D59): a knock is heard, dies away within a quarter of a
// second, stays within full scale even when four come at once, a harder
// knock is louder, and a whoop's is higher than a 5"'s. LIBFPV_KNOCK_WAV=path
// writes a few to a WAV file to listen to.
static void testKnock() {
    const uint32_t rate = 48000, block = 480;
    // `prop`: a strike of motor 0's prop, spinning at 15000 rpm
    auto render = [&](float strength, float pitch, bool prop, int count, std::vector<float> &out) {
        AudioSynth synth;
        synth.configure(rate, 2);
        synth.setVolume(1.0f, 1.0f, 1.0f);
        AudioParams p;
        p.hearing.gain = 1;
        if (prop) p.rpm[0] = 15000;
        synth.setParams(p);
        std::vector<float> buf(block * 2);
        synth.read(buf.data(), block);
        for (int i = 0; i < count; i++) synth.knock(strength, pitch, prop ? 0 : -1);
        out.clear();
        for (int b = 0; b < 30; b++) {  // 0.3 s
            synth.read(buf.data(), block);
            out.insert(out.end(), buf.begin(), buf.end());
        }
    };
    auto rmsIn = [&](const std::vector<float> &v, double t0, double t1) {
        size_t a = (size_t)(t0 * rate) * 2, b = std::min(v.size(), (size_t)(t1 * rate) * 2);
        double e = 0;
        for (size_t i = a; i < b; i++) e += (double)v[i] * v[i];
        return std::sqrt(e / std::max<size_t>(1, b - a));
    };
    auto peak = [](const std::vector<float> &v) {
        float m = 0;
        for (float x : v) m = std::fmax(m, std::fabs(x));
        return m;
    };
    // the frequency of the strongest of the first 40 ms (zero crossings of
    // the low-passed sound: the lowest mode)
    auto lowHz = [&](const std::vector<float> &v) {
        float lp = 0, prev = 0;
        int crossings = 0;
        for (size_t i = 0; i < (size_t)(0.04 * rate); i++) {
            lp += (v[2 * i] - lp) * 0.15f;
            if (i > 100 && prev < 0 && lp >= 0) crossings++;
            prev = lp;
        }
        return crossings / 0.04;
    };
    std::vector<float> hard, soft, whoop, four;
    render(1.0f, 1.0f, false, 1, hard);
    render(0.2f, 1.0f, false, 1, soft);
    render(1.0f, 2.2f, false, 1, whoop);
    render(1.0f, 1.0f, false, 4, four);
    double early = rmsIn(hard, 0, 0.05), late = rmsIn(hard, 0.26, 0.3);
    std::printf("knock: rms %.3f in the first 50 ms, %.1e after 260 ms; soft %.3f; peak of four %.2f; "
                "lowest mode %.0f Hz (5\") and %.0f Hz (whoop)\n",
                early, late, rmsIn(soft, 0, 0.05), peak(four), lowHz(hard), lowHz(whoop));
    CHECK(early > 0.02, "a knock is heard (rms %.3f)", early);
    CHECK(late < 1e-4, "and is gone after a quarter of a second (rms %.1e)", late);
    CHECK(rmsIn(soft, 0, 0.05) < early * 0.4, "a soft knock is quieter");
    CHECK(peak(four) <= 1.0f, "four at once stay within full scale (%.2f)", peak(four));
    CHECK(lowHz(whoop) > lowHz(hard) * 1.5, "a whoop knocks higher (%.0f vs %.0f Hz)", lowHz(whoop), lowHz(hard));
    if (const char *path = std::getenv("LIBFPV_KNOCK_WAV")) {
        // a soft, a medium and a hard knock of a 5", then of a whoop, then a prop strike
        std::vector<float> all, one;
        for (float pitch : {1.0f, 2.2f})
            for (float st : {0.2f, 0.5f, 1.0f}) {
                render(st, pitch, false, 1, one);
                all.insert(all.end(), one.begin(), one.end());
            }
        render(0.6f, 1.0f, true, 1, one);
        all.insert(all.end(), one.begin(), one.end());
        writeWav(path, all, rate);
    }
}

// A twig's snap (D107): heard at once, gone within 0.16 s, brighter than a
// knock and brighter still for a thin twig, within full scale when four come
// together. LIBFPV_SNAP_WAV=path writes twigs of 3, 6, 10 and 15 mm, each cut
// by a blade and then broken by the frame.
static void testSnap() {
    const uint32_t rate = 48000, block = 480;
    auto render = [&](float thickness, bool prop, int count, bool knock) {
        AudioSynth synth;
        synth.configure(rate, 2);
        synth.setVolume(1.0f, 1.0f, 1.0f);
        AudioParams p;
        p.hearing.gain = 1;
        p.rpm[0] = prop ? 15000.0f : 0.0f;
        p.load[0] = 0;
        p.maxRpm = 1e7f;  // the motor itself silent: only the blades' ticks
        synth.setParams(p);
        std::vector<float> buf(block * 2), out;
        for (int b = 0; b < 10; b++) synth.read(buf.data(), block);
        for (int i = 0; i < count; i++) {
            if (knock) synth.knock(0.6f, 1.0f, -1);
            else synth.snap(0.6f * std::sqrt(thickness / 0.008f), thickness, prop ? 0 : -1);
        }
        for (int b = 0; b < 30; b++) {  // 0.3 s
            synth.read(buf.data(), block);
            out.insert(out.end(), buf.begin(), buf.end());
        }
        return out;
    };
    auto rmsIn = [&](const std::vector<float> &v, double t0, double t1) {
        size_t a = (size_t)(t0 * rate) * 2, b = std::min(v.size(), (size_t)(t1 * rate) * 2);
        double e = 0;
        for (size_t i = a; i < b; i++) e += (double)v[i] * v[i];
        return std::sqrt(e / std::max<size_t>(1, b - a));
    };
    // how much of it is change from sample to sample: 0 dull .. 2 bright
    auto bright = [&](const std::vector<float> &v) {
        double d = 0, e = 0;
        for (size_t i = 2; i < (size_t)(0.03 * rate) * 2; i += 2) {
            d += ((double)v[i] - v[i - 2]) * ((double)v[i] - v[i - 2]);
            e += (double)v[i] * v[i];
        }
        return std::sqrt(d / std::max(1e-12, e));
    };
    std::vector<float> twig = render(0.006f, true, 1, false), thin = render(0.003f, false, 1, false),
                       thick = render(0.015f, false, 1, false), frame = render(0.006f, false, 1, false),
                       four = render(0.015f, true, 4, false), knock = render(0, false, 1, true);
    float top = 0;
    for (float x : four) top = std::fmax(top, std::fabs(x));
    std::printf("snap: rms %.3f in the first 30 ms, %.1e after 200 ms; brightness thin %.2f, thick %.2f, a knock %.2f; "
                "blades add %.0f %%; peak of four %.2f\n",
                rmsIn(twig, 0, 0.03), rmsIn(twig, 0.2, 0.3), bright(thin), bright(thick), bright(knock),
                100 * (rmsIn(twig, 0, 0.05) / rmsIn(frame, 0, 0.05) - 1), top);
    CHECK(rmsIn(twig, 0, 0.03) > 0.02, "a twig is heard (rms %.3f)", rmsIn(twig, 0, 0.03));
    CHECK(rmsIn(twig, 0.2, 0.3) < 1e-4, "and gone soon (rms %.1e)", rmsIn(twig, 0.2, 0.3));
    CHECK(rmsIn(twig, 0, 0.05) > rmsIn(frame, 0, 0.05), "the blades clipping it are heard");
    CHECK(bright(thin) > bright(thick) && bright(thick) > bright(knock), "a snap is brighter than a knock, a thin twig's most");
    CHECK(rmsIn(thick, 0, 0.05) > rmsIn(thin, 0, 0.05), "a thicker twig is louder");
    CHECK(top <= 1.0f, "four at once stay within full scale (%.2f)", top);
    if (const char *path = std::getenv("LIBFPV_SNAP_WAV")) {
        std::vector<float> all;
        for (float d : {0.003f, 0.006f, 0.010f, 0.015f})
            for (bool prop : {true, false}) {
                std::vector<float> one = render(d, prop, 1, false);
                all.insert(all.end(), one.begin(), one.end());
                all.insert(all.end(), rate, 0.0f);
            }
        writeWav(path, all, rate);
    }
}

// The power of one frequency in a mono signal (Hann window), as the rms of
// the sine there.
static double toneRms(const std::vector<float> &x, double hz, double rate) {
    double re = 0, im = 0, w = 0;
    for (size_t i = 0; i < x.size(); i++) {
        double h = 0.5 - 0.5 * std::cos(6.283185307179586 * i / x.size()), a = 6.283185307179586 * hz * i / rate;
        re += h * x[i] * std::cos(a), im -= h * x[i] * std::sin(a), w += h;
    }
    return std::sqrt(2 * (re * re + im * im)) / w;
}

// One second of a quad's measured sound (MotorSound), mono.
static std::vector<float> measuredSound(const MotorSound &sound, float rpm, float axis, uint32_t rate = 48000,
                                        float fromPilot = 1) {
    AudioSynth synth;
    synth.configure(rate, 1);
    synth.setVolume(1.0f, 1.0f, 1.0f);
    AudioParams p;
    p.sound = sound;
    for (float &r : p.rpm) r = rpm;
    p.hearing.fromPilot = fromPilot;
    p.hearing.gain = 1;
    p.hearing.delay = 0.01f;
    p.hearing.axis = axis;
    synth.setParams(p);
    std::vector<float> out(rate), buf(480);
    for (int i = 0; i < 300; i++) synth.read(buf.data(), 480);  // settle: the glides, the cross-fade from onboard
    for (size_t i = 0; i + 480 <= out.size(); i += 480) {
        synth.read(buf.data(), 480);
        std::copy(buf.begin(), buf.end(), out.begin() + i);
    }
    return out;
}

// A measured sound (D66) plays the levels its preset gives: each tone at its
// order of the shaft, its own power of the rpm and its share along the
// rotors' axis; the noise's bands at their density, whatever the sample rate.
static void testMeasuredSound() {
    MotorSound s;
    s.gain = 1;
    s.rpm = 30000;
    s.tones = 3;
    s.tone[0] = {1, -40, 3, 0};
    s.tone[1] = {3, -30, 2, 0};
    s.tone[2] = {6, -34, 2, 0.9f};
    // four motors in phase add up in amplitude: 6 dB over four unrelated ones
    auto level = [&](float rpm, int order, float axis) {
        return db(toneRms(measuredSound(s, rpm, axis), rpm / 60.0 * order, 48000), 2.0);
    };
    double one = level(30000, 1, 1), blade = level(30000, 3, 1), twice = level(30000, 6, 1);
    std::printf("measured sound: tones %.1f %.1f %.1f dB (asked -40 -30 -34)\n", one, blade, twice);
    CHECK(std::fabs(one + 40) < 0.7 && std::fabs(blade + 30) < 0.7 && std::fabs(twice + 34) < 0.7,
          "each tone at its level (%.1f %.1f %.1f)", one, blade, twice);
    double slower = level(15000, 1, 1) - one, slowerBlade = level(15000, 3, 1) - blade;
    CHECK(std::fabs(slower + 18.06) < 0.7 && std::fabs(slowerBlade + 12.04) < 0.7,
          "half the rpm: rpm^3 and rpm^2 (%.1f and %.1f dB)", slower, slowerBlade);
    // rpm^6 up to twice the rpm (36 dB), its square from there (12 dB), and
    // quiet enough to stay clear of the soft clipping
    MotorSound steep = s;
    steep.gain = 0.01f;
    steep.tone[1].rpmPower = 6;
    double base = toneRms(measuredSound(steep, 30000, 1), 1500, 48000);
    double doubled = db(toneRms(measuredSound(steep, 60000, 1, 192000), 3000, 192000), base);
    double fourfold = db(toneRms(measuredSound(steep, 120000, 1, 192000), 6000, 192000), base);
    std::printf("measured sound: a steep tone at 2x and 4x the rpm %+.1f %+.1f dB\n", doubled, fourfold);
    CHECK(std::fabs(doubled - 36.1) < 1.5 && std::fabs(fourfold - 48.2) < 2.5,
          "a steep tone doesn't run away past twice the rpm (%.1f, %.1f dB)", doubled, fourfold);
    double edge = level(30000, 6, 0) - twice, edgeBlade = level(30000, 3, 0) - blade;
    std::printf("measured sound: edge-on %.1f dB (order 6, 0.9 axial), %.1f dB (order 3, none)\n", edge, edgeBlade);
    CHECK(std::fabs(edge + 10) < 0.7 && std::fabs(edgeBlade) < 0.3, "a dipole's edge is quiet (%.1f, %.1f dB)", edge,
          edgeBlade);
    CHECK(toneRms(measuredSound(s, 30000, 1), 3500, 48000) < 1e-3, "nothing at an order it doesn't have");

    MotorSound n;
    n.gain = 1;
    n.rpm = 30000;
    n.bands = 1;
    n.band[0] = {3000, 2, -60};
    // the band-pass's noise bandwidth is pi / 2 hz / q
    double want = -60 + 10 * std::log10(1.5707963 * 3000 / 2);
    for (uint32_t rate : {32000u, 48000u, 96000u}) {
        // onboard: from the pilot the air takes some of it, more at a low sample rate
        double got = db(monoRms(measuredSound(n, 30000, 1, rate, 0)), 1);
        std::printf("measured sound: noise %.1f dB at %u Hz (asked %.1f)\n", got, rate, want);
        CHECK(std::fabs(got - want) < 1.0, "the noise's level at %u Hz (%.1f, not %.1f dB)", rate, got, want);
    }
    CHECK(monoRms(measuredSound(n, 0, 1)) < 1e-6, "silent with the motors stopped");

    // loud and changing fast: no NaN, within full scale, no click (a step
    // much larger than the sound's own)
    s.gain = 4;
    AudioSynth synth;
    synth.configure(48000, 2);
    synth.setVolume(1.0f, 1.0f, 1.0f);
    std::vector<float> buf(960), all;
    AudioParams p;
    p.sound = s;
    p.sound.tone[2].level = -120;
    for (int i = 0; i < 200; i++) {
        for (float &r : p.rpm) r = i / 20 % 2 ? 40000.0f : 12000.0f;
        synth.setParams(p);
        synth.read(buf.data(), 480);
        all.insert(all.end(), buf.begin(), buf.end());
    }
    bool finite = true;
    double peak = 0;
    for (float v : all) finite = finite && std::isfinite(v), peak = std::fmax(peak, std::fabs(v));
    CHECK(finite && peak <= 1.0, "stays within full scale (%.2f)", peak);
    // the steepest the tones themselves can be at 40000 rpm, all four motors
    // in phase: each one's peak times 2 pi f / 48000
    double steepest = 0;
    for (int i = 0; i < 2; i++) {
        const MotorSound::Tone &o = p.sound.tone[i];
        double tonePeak = 4 * 0.7071 * s.gain * std::pow(10, o.level / 20) * std::pow(40.0 / 30.0, o.rpmPower);
        steepest += tonePeak * 6.283185 * o.order * 40000 / 60 / 48000;
    }
    CHECK(maxStep(all, 0, all.size() / 2) < steepest * 1.02, "rpm steps don't click (%.3f)", maxStep(all, 0, all.size() / 2));
}

// The echo off a far reflector (a rock face): a short beep comes back
// after the echo's extra delay, as loud as its gain says. A jump of the
// reflector fades the echo across instead of bending its pitch, so it never
// clicks; an echo later than the delay line holds is left out.
static std::vector<float> farEcho(float echoDelay, float gain, float beepFrom, float beepTo, float seconds,
                                  float delayAfter = -1) {
    const uint32_t rate = 44100, block = 256;
    AudioSynth synth;
    synth.configure(rate, 1);
    synth.setVolume(1.0f, 1.0f, 0.0f);
    AudioParams p;
    p.hearing.fromPilot = 1;
    p.hearing.gain = 0.5f;
    p.hearing.delay = 0.01f;
    p.hearing.farEchoDelay = echoDelay;
    p.hearing.farEchoGain = gain;
    std::vector<float> out, buf(block);
    for (double t = 0; t < seconds; t += (double)block / rate) {
        bool beep = t >= beepFrom && t < beepTo;
        if (beep != p.motorBeep || (delayAfter >= 0 && t >= 1.0 && p.hearing.farEchoDelay != delayAfter)) {
            p.beeper = p.motorBeep = beep;
            if (delayAfter >= 0 && t >= 1.0) p.hearing.farEchoDelay = delayAfter;
            synth.setParams(p);
        }
        synth.read(buf.data(), block);
        out.insert(out.end(), buf.begin(), buf.end());
    }
    return out;
}

static double rmsMono(const std::vector<float> &x, double from, double to) {
    size_t a = (size_t)(from * 44100), b = std::min(x.size(), (size_t)(to * 44100));
    double sum = 0;
    for (size_t i = a; i < b; i++) sum += (double)x[i] * x[i];
    return std::sqrt(sum / std::fmax(1.0, (double)(b - a)));
}

static void testFarEcho() {
    // a beep at 0.6-0.8 s, the echo 0.7 s later (a cliff 120 m behind the pilot)
    std::vector<float> x = farEcho(0.7f, 0.5f, 0.6f, 0.8f, 2.0f);
    // the same part of the beep in both (its start has a transient)
    double direct = rmsMono(x, 0.72, 0.79), gap = rmsMono(x, 0.9, 1.25), echo = rmsMono(x, 1.42, 1.49);
    std::printf("far echo: direct %.4f, between %.6f, echo %.4f (%.1f dB)\n", direct, gap, echo, db(echo, direct));
    CHECK(gap < direct * 0.01, "silence between the beep and its echo (%.6f)", gap);
    CHECK(std::fabs(db(echo, direct) - db(0.5, 1)) < 1.5, "the echo at its gain (%.1f dB)", db(echo, direct));
    // later than the line holds (2.5 s): left out
    std::vector<float> late = farEcho(2.6f, 0.5f, 0.6f, 0.8f, 3.6f);
    CHECK(rmsMono(late, 3.25, 3.38) < rmsMono(late, 0.65, 0.78) * 0.01, "an echo too late is left out");
    // a steady tone whose reflector jumps from 0.3 to 0.9 s at 1 s: no click
    std::vector<float> j = farEcho(0.3f, 0.3f, 0.3f, 3.0f, 3.0f, 0.9f);
    size_t at = 44100;
    double steady = 0, moving = 0;
    for (size_t i = at - 22050; i < at; i++) steady = std::fmax(steady, std::fabs(j[i] - j[i - 1]));
    for (size_t i = at; i < at + 44100; i++) moving = std::fmax(moving, std::fabs(j[i] - j[i - 1]));
    std::printf("far echo: largest step %.4f steady, %.4f across a jump\n", steady, moving);
    CHECK(moving < steady * 1.3, "a jumping reflector doesn't click (%.4f vs %.4f)", moving, steady);
    double after = rmsMono(j, 2.4, 2.9), before = rmsMono(j, 0.7, 0.95);
    CHECK(std::fabs(db(after, before)) < 3.0, "the echo is back after the jump (%.1f dB)", db(after, before));
}

// Broken props (D108): one is quieter than a whole one at the same rpm, and
// even spun up to full rpm at a high current, as Betaflight does for want of
// thrust, no louder than the whole props at cruise (it was 22 dB, and 6 dB while
// that current counted as load on the blades). The motor under it is still heard, and
// a prop that breaks doesn't click. Both voices: the generic and a measured one.
static void testBrokenProps() {
    const uint32_t rate = 48000, block = 480;
    MotorSound tuned;
    tuned.gain = 0.1f, tuned.rpm = 15000;
    tuned.tones = 2, tuned.bands = 1;
    tuned.tone[0].order = 1, tuned.tone[0].level = -6;
    tuned.tone[1].order = 3, tuned.tone[1].level = 0;
    tuned.band[0].hz = 3000, tuned.band[0].level = -40;
    for (bool measured : {false, true}) {
        // `after`: the damage from 0.5 s on
        auto render = [&](float rpm, float load, float before, float after) {
            AudioSynth synth;
            synth.configure(rate, 2);
            synth.setVolume(1.0f, 1.0f, 1.0f);
            AudioParams p;
            p.maxRpm = 33000;
            if (measured) p.sound = tuned;
            // apart, so their phases don't add up by chance
            for (int m = 0; m < 4; m++) p.rpm[m] = rpm * (1 + 0.013f * m), p.load[m] = load, p.damage[m] = before;
            synth.setParams(p);
            std::vector<float> out, buf(block * 2);
            for (int b = 0; b < 250; b++) {
                if (b == 50) {
                    for (float &d : p.damage) d = after;
                    synth.setParams(p);
                }
                synth.read(buf.data(), block);
                out.insert(out.end(), buf.begin(), buf.end());
            }
            return out;
        };
        auto settled = [&](const std::vector<float> &v) { return rms({v.begin() + 100 * block * 2, v.end()}, 0); };
        double cruise = settled(render(13000, 0.2f, 0, 0)), punch = settled(render(31000, 0.8f, 0, 0));
        double chipped = settled(render(31000, 0.8f, 0, 0.3f)), broken = settled(render(31000, 0.8f, 0, 1));
        std::printf("broken props (%s): against whole ones at the same 31000 rpm %+.1f dB (chipped %+.1f dB), "
                    "against cruise %+.1f dB\n",
                    measured ? "measured" : "generic", db(broken, punch), db(chipped, punch), db(broken, cruise));
        CHECK(db(chipped, punch) < 0.5, "a chipped prop is no louder (%+.1f dB)", db(chipped, punch));
        CHECK(db(broken, punch) < -12, "a broken one is much quieter (%+.1f dB)", db(broken, punch));
        CHECK(broken > punch * 0.03, "but the motor is still heard (%+.1f dB)", db(broken, punch));
        CHECK(db(broken, cruise) < 3, "at full rpm and current no louder than whole ones at cruise (%+.1f dB)", db(broken, cruise));
        std::vector<float> breaks = render(31000, 0.8f, 0, 1);
        double steady = maxStep(breaks, 20 * block, 49 * block), moving = maxStep(breaks, 49 * block, 60 * block);
        CHECK(moving < steady * 1.2, "breaking doesn't click (%.4f vs %.4f)", moving, steady);
    }
}

int main() {
    testKnock();
    testSnap();
    testBrokenProps();
    testMeasuredSound();
    testEars();
    testFarEcho();
    testWindNoise();
    for (float fps : {25.0f, 30.0f, 60.0f}) {
        double expected;
        std::vector<double> f = pitches(20.0f, fps, expected);
        double mean = 0, worst = 0;
        for (double v : f) mean += v;
        mean /= f.empty() ? 1 : f.size();
        for (double v : f) worst = std::fmax(worst, std::fabs(v - mean));
        std::printf("doppler at %2.0f fps: %.1f Hz (theory %.1f), worst deviation %.2f Hz (%.3f %%)\n", fps, mean,
                    expected, worst, 100 * worst / mean);
        CHECK(!f.empty() && std::fabs(mean - expected) < 2.0, "the shift is the theory's (%.1f vs %.1f Hz)", mean,
              expected);
        // a wobble of 0.3 % is 5 cents; the staircase gave several percent
        CHECK(worst < mean * 0.003, "steady pitch at %.0f fps (worst %.2f Hz off)", fps, worst);
    }
    std::printf(g_failures ? "%d failures\n" : "all synth checks passed\n", g_failures);
    return g_failures ? 1 : 0;
}
