// Road surface model: per-surface static and dynamic friction, with the dynamic value reached at a
// slip speed. Hard surfaces lose grip when the tyre slides; loose surfaces gain grip as material piles
// up in front of the tyre. Every number is tunable from the [DriftSurface] section of Game.ini
// (LoadSurfaceIni); LegacyFlat=1 restores the old flat grip multiplier plus drag.
#include "drift/Vehicle.h"

#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <unordered_map>

namespace drift {

namespace {

constexpr int kSurfaceCount = static_cast<int>(Surface::Count);

SurfaceModel DefaultModel() {
	SurfaceModel m;
	m.legacy_flat = false;
	auto set = [&](Surface s, double st, double dy, double slip, double drag, bool road, double lg, double ld) {
		SurfaceTuning& t = m.surface[static_cast<int>(s)];
		t.static_friction = st;
		t.dynamic_friction = dy;
		t.slip_speed = slip;
		t.drag = drag;
		t.road = road;
		t.legacy_grip = lg;
		t.legacy_drag = ld;
	};
	// Tarmac is unchanged from the old build: the tyre's own friction law supplies the slide falloff.
	set(Surface::Asphalt, 1.00, 1.00, 2.0, 0.00, true, 1.00, 0.00);
	set(Surface::Kerb, 0.93, 0.93, 2.0, 0.00, true, 0.93, 0.00);
	set(Surface::Concrete, 0.95, 0.95, 2.0, 0.00, true, 0.95, 0.00);
	// Loose surfaces: grip rises with sliding until the dynamic value, and they drag the car down
	// separately from that grip (the drag coefficient multiplies Fz along the tyre's forward axis).
	set(Surface::Dirt, 0.72, 0.90, 2.0, 0.04, false, 0.72, 0.05);
	set(Surface::Grass, 0.58, 0.66, 2.0, 0.06, false, 0.58, 0.09);
	set(Surface::Gravel, 0.55, 0.90, 2.0, 0.12, false, 0.55, 0.20);
	set(Surface::Sand, 0.50, 0.85, 2.0, 0.22, false, 0.50, 0.30);
	set(Surface::Snow, 0.50, 0.40, 2.0, 0.06, false, 0.50, 0.10);
	// Hard low-grip surfaces lose grip when sliding.
	set(Surface::Ice, 0.18, 0.12, 1.5, 0.00, true, 0.18, 0.00);
	set(Surface::Mud, 0.40, 0.60, 2.0, 0.10, false, 0.40, 0.15);
	set(Surface::Rock, 0.90, 0.80, 2.0, 0.00, true, 0.90, 0.00);
	set(Surface::Paint, 0.35, 0.28, 2.0, 0.00, true, 0.35, 0.00);
	// Paving has full asphalt grip but a much coarser bump texture (roughness without lost grip).
	set(Surface::Paving, 1.00, 1.00, 2.0, 0.00, true, 1.00, 0.00);
	// Dust: loose, dusty ground. Its grip is moderate and it drags strongly on its own.
	set(Surface::Dust, 0.62, 0.82, 2.0, 0.14, false, 0.62, 0.16);
	// Authored road detail (real scales): asphalt aggregate is mm-scale at a few cm wavelength, a kerb is a
	// few cm high, expansion joints are a few mm deep.
	auto detail = [&](Surface s, double amp, double wave, double raise, double seam_amp, double seam_spacing) {
		SurfaceTuning& t = m.surface[static_cast<int>(s)];
		t.bump_amp = amp;
		t.bump_wave = wave;
		t.raise = raise;
		t.seam_amp = seam_amp;
		t.seam_spacing = seam_spacing;
	};
	detail(Surface::Asphalt, 0.001, 0.35, 0.0, 0.004, 16.0);
	detail(Surface::Kerb, 0.006, 0.12, 0.03, 0.0, 16.0);
	detail(Surface::Concrete, 0.0012, 0.08, 0.0, 0.005, 12.0);
	detail(Surface::Dirt, 0.005, 0.25, 0.0, 0.0, 16.0);
	detail(Surface::Grass, 0.004, 0.35, 0.0, 0.0, 16.0);
	detail(Surface::Gravel, 0.006, 0.30, 0.0, 0.0, 16.0);
	detail(Surface::Sand, 0.006, 0.30, 0.0, 0.0, 16.0);
	detail(Surface::Snow, 0.008, 0.20, 0.0, 0.0, 16.0);
	detail(Surface::Ice, 0.0006, 0.15, 0.0, 0.0, 16.0);
	detail(Surface::Mud, 0.008, 0.30, 0.0, 0.0, 16.0);
	detail(Surface::Rock, 0.008, 0.15, 0.0, 0.0, 16.0);
	detail(Surface::Paint, 0.001, 0.35, 0.0, 0.0, 16.0);
	detail(Surface::Paving, 0.005, 0.07, 0.0, 0.003, 12.0);
	detail(Surface::Dust, 0.004, 0.28, 0.0, 0.0, 16.0);
	// AC system/data/surfaces.ini VIBRATION_GAIN / VIBRATION_LENGTH (FFB rumble channel): the kerb is
	// a 1.0-gain, 1.5 m sawtooth; grass and sand rumble weaker (0.2) at 0.6 m and 0.3 m.
	m.surface[static_cast<int>(Surface::Kerb)].vib_gain = 1.0;
	m.surface[static_cast<int>(Surface::Kerb)].vib_len = 1.5;
	m.surface[static_cast<int>(Surface::Grass)].vib_gain = 0.2;
	m.surface[static_cast<int>(Surface::Grass)].vib_len = 0.6;
	m.surface[static_cast<int>(Surface::Sand)].vib_gain = 0.2;
	m.surface[static_cast<int>(Surface::Sand)].vib_len = 0.3;
	// DR2 loose-surface degradation (surface_materials.xml, gravel family GLD_): when a track degrades,
	// the bump amplitude doubles and the wavelength shortens to 0.9 of its fresh value.
	auto degrade = [&](Surface s, double amp_scale, double wave_scale) {
		SurfaceTuning& t = m.surface[static_cast<int>(s)];
		t.bump_amp_degraded_scale = amp_scale;
		t.bump_wave_degraded_scale = wave_scale;
	};
	degrade(Surface::Dirt, 2.0, 0.9);
	degrade(Surface::Gravel, 2.0, 0.9);
	degrade(Surface::Sand, 2.0, 0.9);
	degrade(Surface::Dust, 2.0, 0.9);
	return m;
}

SurfaceModel g_model = DefaultModel();

std::string Lower(std::string s) {
	for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
	return s;
}

std::string Trim(const std::string& s) {
	size_t a = 0, b = s.size();
	while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
	while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
	return s.substr(a, b - a);
}

bool ParseSurface(const std::string& name, Surface& out) {
	static const struct { const char* name; Surface s; } kNames[] = {
		{"tarmac", Surface::Asphalt}, {"asphalt", Surface::Asphalt}, {"kerb", Surface::Kerb},
		{"concrete", Surface::Concrete}, {"dirt", Surface::Dirt}, {"grass", Surface::Grass},
		{"gravel", Surface::Gravel}, {"sand", Surface::Sand}, {"snow", Surface::Snow},
		{"ice", Surface::Ice}, {"mud", Surface::Mud}, {"rock", Surface::Rock}, {"paint", Surface::Paint},
		{"paving", Surface::Paving}, {"dust", Surface::Dust},
	};
	for (const auto& n : kNames)
		if (name == n.name) { out = n.s; return true; }
	return false;
}

}  // namespace

const SurfaceModel& GetSurfaceModel() { return g_model; }
void SetSurfaceModel(const SurfaceModel& m) { g_model = m; }
void ResetSurfaceModel() { g_model = DefaultModel(); }

double SurfaceFriction(Surface s, double v_slide) {
	const int i = static_cast<int>(s);
	if (i < 0 || i >= kSurfaceCount) return 1.0;
	const SurfaceTuning& t = g_model.surface[i];
	if (g_model.legacy_flat) return t.legacy_grip;
	const double v = v_slide > 0.0 ? v_slide : 0.0;
	const double k = t.slip_speed > 1e-4 ? (v < t.slip_speed ? v / t.slip_speed : 1.0) : 1.0;
	return t.static_friction + (t.dynamic_friction - t.static_friction) * k;
}

SurfaceInfo GetSurfaceInfo(Surface s) {
	const int i = static_cast<int>(s);
	if (i < 0 || i >= kSurfaceCount) return {1.0, 0.0, true};
	const SurfaceTuning& t = g_model.surface[i];
	if (g_model.legacy_flat) return {t.legacy_grip, t.legacy_drag, t.road};
	return {t.static_friction, t.drag, t.road};
}

double Degradation() {
	const double d = g_model.degradation;
	return d < 0.0 ? 0.0 : (d > 1.0 ? 1.0 : d);
}

SurfaceSampleInfo GetSurfaceSample(Surface s) {
	SurfaceSampleInfo out;
	const int i = static_cast<int>(s);
	if (i < 0 || i >= kSurfaceCount) return out;
	const SurfaceTuning& t = g_model.surface[i];
	const double deg = Degradation();
	out.roughness = t.bump_amp * (1.0 + (t.bump_amp_degraded_scale - 1.0) * deg);
	out.road = t.road ? 1.0 : 0.0;
	out.kerb = s == Surface::Kerb ? 1.0 : 0.0;
	out.loose = (!t.road && s != Surface::Kerb) ? 1.0 : 0.0;
	out.vib_gain = t.vib_gain;
	out.vib_len = t.vib_len;
	if (g_model.legacy_flat) {
		out.grip = t.legacy_grip;
		out.dynamic_grip = t.legacy_grip;
		out.slip_speed = 1.0;   // flat: the curve never moves off the legacy multiplier
		out.drag = t.legacy_drag;
	} else {
		out.grip = t.static_friction;
		out.dynamic_grip = t.dynamic_friction;
		out.slip_speed = t.slip_speed;
		out.drag = t.drag;
	}
	return out;
}

SurfaceContact MakeSurfaceContact(Surface s) {
	SurfaceContact c;
	AddSurfaceContact(c, s, 1.0);
	NormalizeSurfaceContact(c);
	return c;
}

void AddSurfaceContact(SurfaceContact& out, Surface s, double weight) {
	const int i = static_cast<int>(s);
	if (i < 0 || i >= kSurfaceCount || weight <= 0.0) return;
	out.weights[static_cast<size_t>(i)] += weight;
}

void NormalizeSurfaceContact(SurfaceContact& c) {
	double sum = 0.0, rough = 0.0, drag = 0.0, road = 0.0, kerb = 0.0, loose = 0.0, grip = 0.0;
	double vibg = 0.0, vibl = 0.0, vibln = 0.0;
	int dom = static_cast<int>(Surface::Asphalt);
	double dom_w = 0.0;
	for (int i = 0; i < kSurfaceCount; ++i) {
		const double w = c.weights[static_cast<size_t>(i)];
		if (w <= 0.0) continue;
		const SurfaceSampleInfo si = GetSurfaceSample(static_cast<Surface>(i));
		sum += w;
		rough += w * si.roughness;
		drag += w * si.drag;
		road += w * si.road;
		kerb += w * si.kerb;
		loose += w * si.loose;
		vibg += w * si.vib_gain;
		if (si.vib_gain > 0.0 && si.vib_len > 0.0) { vibl += w * si.vib_len; vibln += w; }
		grip += w * si.grip;
		if (w > dom_w) { dom_w = w; dom = i; }
	}
	if (sum <= 1e-12) {
		c = MakeSurfaceContact(Surface::Asphalt);
		return;
	}
	c.grip = grip / sum;
	c.roughness = rough / sum;
	c.drag = drag / sum;
	c.road = road / sum;
	c.kerb = kerb / sum;
	c.loose = loose / sum;
	c.vib_gain = vibg / sum;
	c.vib_len = vibln > 0.0 ? vibl / vibln : 0.0;
	c.dominant = dom;
}

double SurfaceContactGrip(const SurfaceContact& c, double v_slide) {
	double sum = 0.0, grip = 0.0;
	for (int i = 0; i < kSurfaceCount; ++i) {
		const double w = c.weights[static_cast<size_t>(i)];
		if (w <= 0.0) continue;
		sum += w;
		grip += w * SurfaceFriction(static_cast<Surface>(i), v_slide);
	}
	double g = sum > 1e-12 ? grip / sum : SurfaceFriction(Surface::Asphalt, v_slide);
	// Rubber layer on the footprint: the embedded rubber film (racing line) adds grip, loose marbles
	// (off the line) take grip away. Same blended contact values as the surface curves, so it scales
	// with the footprint and with the slip through the tyre force -> kingpin FFB chain.
	if (!g_model.legacy_flat) {
		g *= 1.0 + g_model.rubber_grip_gain * c.rubber - g_model.marble_grip_loss * c.marbles;
		if (g < 0.05) g = 0.05;
	}
	return g;
}

// --- Racing-line rubber and off-line marbles ---------------------------------
namespace {

struct RubberCell {
	float rubber = 0.0f;
	float marbles = 0.0f;
};

struct RubberGrid {
	std::unordered_map<uint64_t, RubberCell> cells;
	unsigned long long version = 0;
};

RubberGrid g_rubber;

uint64_t CellKey(int ix, int iz) {
	return (static_cast<uint64_t>(static_cast<uint32_t>(ix)) << 32) | static_cast<uint32_t>(iz);
}

// Bilinear cell lookup: fx/fz are cell indices with cell centres on whole numbers.
struct CellWeights {
	int ix = 0, iz = 0;
	double tx = 0.0, tz = 0.0;
};
CellWeights WeightsAt(double x, double z) {
	const double fx = x / kRubberCellSize - 0.5;
	const double fz = z / kRubberCellSize - 0.5;
	const double ffx = std::floor(fx), ffz = std::floor(fz);
	CellWeights w;
	w.ix = static_cast<int>(ffx);
	w.iz = static_cast<int>(ffz);
	w.tx = fx - ffx;
	w.tz = fz - ffz;
	return w;
}

template <typename Fn>
void ForEachWeight(const Vec3& p, Fn fn) {
	const CellWeights w = WeightsAt(p.x, p.z);
	fn(w.ix, w.iz, (1.0 - w.tx) * (1.0 - w.tz));
	fn(w.ix + 1, w.iz, w.tx * (1.0 - w.tz));
	fn(w.ix, w.iz + 1, (1.0 - w.tx) * w.tz);
	fn(w.ix + 1, w.iz + 1, w.tx * w.tz);
}

double SampleField(const Vec3& p, bool marbles) {
	double v = 0.0;
	ForEachWeight(p, [&](int ix, int iz, double wt) {
		if (wt <= 0.0) return;
		auto it = g_rubber.cells.find(CellKey(ix, iz));
		if (it == g_rubber.cells.end()) return;
		v += wt * (marbles ? it->second.marbles : it->second.rubber);
	});
	return v;
}

}  // namespace

double RubberAt(const Vec3& p) { return SampleField(p, false); }
double MarblesAt(const Vec3& p) { return SampleField(p, true); }

void AddRubber(const Vec3& p, double amount) {
	if (amount <= 0.0) return;
	ForEachWeight(p, [&](int ix, int iz, double wt) {
		if (wt <= 0.0) return;
		RubberCell& c = g_rubber.cells[CellKey(ix, iz)];
		c.rubber = static_cast<float>(std::fmin(1.0, c.rubber + amount * wt));
	});
	++g_rubber.version;
}

void AddMarbles(const Vec3& p, double amount) {
	if (amount <= 0.0) return;
	ForEachWeight(p, [&](int ix, int iz, double wt) {
		if (wt <= 0.0) return;
		RubberCell& c = g_rubber.cells[CellKey(ix, iz)];
		c.marbles = static_cast<float>(std::fmin(1.0, c.marbles + amount * wt));
	});
	++g_rubber.version;
}

void SweepMarbles(const Vec3& p, double amount) {
	if (amount <= 0.0) return;
	bool changed = false;
	ForEachWeight(p, [&](int ix, int iz, double wt) {
		if (wt <= 0.0) return;
		auto it = g_rubber.cells.find(CellKey(ix, iz));
		if (it == g_rubber.cells.end() || it->second.marbles <= 0.0f) return;
		const double left = std::fmax(0.0, it->second.marbles - amount * wt);
		if (left != it->second.marbles) {
			it->second.marbles = static_cast<float>(left);
			changed = true;
		}
	});
	if (changed) ++g_rubber.version;
}

void ResetRubberField() {
	g_rubber.cells.clear();
	++g_rubber.version;
}

unsigned long long RubberFieldVersion() { return g_rubber.version; }

void RubberFieldCells(std::vector<RubberCellSample>& out) {
	out.clear();
	out.reserve(g_rubber.cells.size());
	for (const auto& kv : g_rubber.cells) {
		const RubberCell& c = kv.second;
		if (c.rubber <= 0.0f && c.marbles <= 0.0f) continue;
		RubberCellSample s;
		s.ix = static_cast<int>(static_cast<int32_t>(kv.first >> 32));
		s.iz = static_cast<int>(static_cast<int32_t>(kv.first & 0xffffffffu));
		s.rubber = c.rubber;
		s.marbles = c.marbles;
		out.push_back(s);
	}
}

RubberFieldStats GetRubberFieldStats() {
	RubberFieldStats st;
	for (const auto& kv : g_rubber.cells) {
		const RubberCell& c = kv.second;
		if (c.rubber <= 0.0f && c.marbles <= 0.0f) continue;
		++st.cells;
		st.sum_rubber += c.rubber;
		st.sum_marbles += c.marbles;
		st.max_rubber = std::fmax(st.max_rubber, c.rubber);
		st.max_marbles = std::fmax(st.max_marbles, c.marbles);
	}
	return st;
}

void SetRubberCell(int ix, int iz, double rubber, double marbles) {
	RubberCell& c = g_rubber.cells[CellKey(ix, iz)];
	c.rubber = static_cast<float>(std::fmax(0.0, std::fmin(1.0, rubber)));
	c.marbles = static_cast<float>(std::fmax(0.0, std::fmin(1.0, marbles)));
	++g_rubber.version;
}

double SurfaceHeightOffset(Surface s, const Vec3& p) {
	const int i = static_cast<int>(s);
	if (i < 0 || i >= kSurfaceCount) return 0.0;
	const SurfaceTuning& t = g_model.surface[i];
	const double deg = Degradation();
	// Degraded surface: bump amplitude and wavelength scale toward the DR2 degraded values. At
	// degradation 0 (the default) the amplitude and wavelength are the authored fresh values.
	const double amp = t.bump_amp * (1.0 + (t.bump_amp_degraded_scale - 1.0) * deg);
	const double wave = t.bump_wave * (1.0 + (t.bump_wave_degraded_scale - 1.0) * deg);
	double h = t.raise;
	if (amp > 0.0 && wave > 1e-4) {
		// Deterministic texture: three incommensurate sine waves across the road (function of world Z, so
		// left and right wheels ride the same profile and a straight line stays straight).
		const double k = 6.283185307179586 / wave;
		h += amp * (0.55 * std::sin(k * p.z) + 0.30 * std::sin(k * 1.7 * p.z + 1.3) + 0.15 * std::sin(k * 2.3 * p.z + 2.7));
	}
	if (t.seam_amp > 0.0 && t.seam_spacing > 0.1) {
		// Narrow groove across world Z every seam_spacing metres (expansion joint): smooth cosine dip.
		const double zz = p.z / t.seam_spacing;
		const double d = std::fabs(zz - std::round(zz)) * t.seam_spacing;
		const double w = 0.12;   // broad beveled joint: the footprint envelops it into one kick
		if (d < w) h -= t.seam_amp * (0.5 + 0.5 * std::cos(3.14159265358979323846 * d / w));
	}
	return h;
}

bool LoadSurfaceIni(const char* path, std::string* error) {
	if (!path) return false;
	std::ifstream in(path);
	if (!in) {
		if (error) *error = std::string("cannot open ") + path;
		return false;
	}
	SurfaceModel m = DefaultModel();   // start from the built-in defaults, then apply the file
	std::string line, section;
	bool ok = true;
	int line_no = 0;
	while (std::getline(in, line)) {
		++line_no;
		const size_t semi = line.find_first_of(";#");
		if (semi != std::string::npos) line.erase(semi);
		line = Trim(line);
		if (line.empty()) continue;
		if (line.front() == '[') {
			section = Lower(Trim(line.substr(1, line.find(']') == std::string::npos ? std::string::npos : line.find(']') - 1)));
			continue;
		}
		if (section != "driftsurface") continue;
		const size_t eq = line.find('=');
		if (eq == std::string::npos) continue;
		const std::string key = Lower(Trim(line.substr(0, eq)));
		const std::string val = Trim(line.substr(eq + 1));
		if (key == "legacyflat") {
			m.legacy_flat = val == "1" || Lower(val) == "true" || Lower(val) == "yes" || Lower(val) == "on";
			continue;
		}
		// Rubber / marble tuning keys (global, not per surface).
		double* rubber_field = nullptr;
		if (key == "rubbergrip") rubber_field = &m.rubber_grip_gain;
		else if (key == "marblegrip") rubber_field = &m.marble_grip_loss;
		else if (key == "rubberrate") rubber_field = &m.rubber_rate;
		else if (key == "rubberrefslip") rubber_field = &m.rubber_ref_slip;
		else if (key == "rubberslipmin") rubber_field = &m.rubber_slip_min;
		else if (key == "rubberloadref") rubber_field = &m.rubber_load_ref;
		else if (key == "marblerate") rubber_field = &m.marble_rate;
		else if (key == "marbleslipmin") rubber_field = &m.marble_slip_min;
		else if (key == "marbleclear") rubber_field = &m.marble_clear_rate;
		else if (key == "degradation") rubber_field = &m.degradation;
		if (rubber_field) {
			char* end = nullptr;
			const double d = std::strtod(val.c_str(), &end);
			if (end == val.c_str()) {
				if (error) *error = "line " + std::to_string(line_no) + ": bad number for " + key;
				ok = false;
			} else {
				*rubber_field = d;
			}
			continue;
		}
		// <Surface><Field>, e.g. GravelDynamic=1.15
		static const char* kFields[] = {"static", "dynamic", "slipspeed", "drag", "road", "legacygrip", "legacydrag",
		                               "bumpamp", "bumpwave", "raise", "seamamp", "seamspacing",
		                               "degradedamp", "degradedwave"};
		bool applied = false;
		for (const char* field : kFields) {
			const std::string f(field);
			if (key.size() <= f.size() || key.compare(key.size() - f.size(), f.size(), f) != 0) continue;
			Surface s;
			if (!ParseSurface(key.substr(0, key.size() - f.size()), s)) break;
			SurfaceTuning& t = m.surface[static_cast<int>(s)];
			if (f == "road") {
				t.road = val == "1" || Lower(val) == "true" || Lower(val) == "yes" || Lower(val) == "on";
			} else {
				char* end = nullptr;
				const double d = std::strtod(val.c_str(), &end);
				if (end == val.c_str()) {
					if (error) *error = "line " + std::to_string(line_no) + ": bad number for " + key;
					ok = false;
					break;
				}
				if (f == "static") t.static_friction = d;
				else if (f == "dynamic") t.dynamic_friction = d;
				else if (f == "slipspeed") t.slip_speed = d;
				else if (f == "drag") t.drag = d;
				else if (f == "legacygrip") t.legacy_grip = d;
				else if (f == "legacydrag") t.legacy_drag = d;
				else if (f == "bumpamp") t.bump_amp = d;
				else if (f == "bumpwave") t.bump_wave = d;
				else if (f == "raise") t.raise = d;
				else if (f == "seamamp") t.seam_amp = d;
				else if (f == "seamspacing") t.seam_spacing = d;
				else if (f == "degradedamp") t.bump_amp_degraded_scale = d;
				else if (f == "degradedwave") t.bump_wave_degraded_scale = d;
			}
			applied = true;
			break;
		}
		(void)applied;
	}
	g_model = m;
	return ok;
}

}  // namespace drift
