#pragma once
// Self-learning for the minigame controller.
// Every round the real fish movement is recorded. Between rounds the recorded movements are
// replayed against a model of the bar with many different settings, and the settings that
// follow the fish best are used for the next round. Progress is saved to disk.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <fstream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

class AutoTuner {
public:
	enum { MARGIN, HORIZON, EMA, FISH_DECAY, FISH_ACC_ALPHA, FISH_ACC_CAP, REACT_DEV, FISH_VEL_CAP, N };
	struct Spec { const char* name; double lo, hi, step; };
	static const Spec& spec(int i) {
		static const Spec s[N] = {
			{ "bb_margin_ratio",    0.10, 0.45, 0.05 },
			{ "bb_sim_horizon",     3.0,  14.0, 1.0  },
			{ "velocity_ema_alpha", 0.30, 1.00, 0.10 },
			{ "fish_vel_decay",     0.50, 1.00, 0.05 },
			{ "fish_accel_alpha",   0.05, 1.00, 0.10 },
			{ "fish_accel_cap",     0.50, 10.0, 1.00 },
			{ "reactive_dev_ratio", 0.25, 0.90, 0.10 },
			{ "fish_velocity_cap",  8.0,  40.0, 4.00 },
		};
		return s[i];
	}
	// Settings that are not learned but that the replay needs.
	struct Fixed {
		double gravity = 1.4, thrust = -2.8, drag = 1.0, boundaryZone = 80, boundaryWeight = 0.5;
		double sliderVelCap = 30, reactiveGrow = 3.0, baseDtMs = 50;
		bool fishBounce = true, reactive = true;
	};
	struct Frame { double dt, fish, lag; };
	struct Trace { double sliderH = 0, lo = 0, hi = 0, start = 0; std::vector<Frame> f; };
	struct Input {
		double fish, slider, sliderH, sliderVel, fishVel, fishAcc, lo, hi, dtRatio, prevDev;
		bool holding, hasPrevDev;
	};
	struct Score { double loss = 0, dev = 0, inside = 0; };

	// Returns true when earlier progress was loaded.
	bool init(const std::string& path, const double* initial, const Fixed& fixed) {
		path_ = path;
		fixed_ = fixed;
		for (int i = 0; i < N; ++i) start_[i] = best_[i] = clampTo(i, initial[i]);
		return load();
	}

	void beginRound() { cur_ = Trace(); heights_.clear(); real_ = Score(); realMs_ = 0; }

	// One control frame. lo/hi = physical track range on screen, lagMs = age of the picture.
	void sample(double dtMs, double fishY, double sliderY, double sliderH, double lo, double hi, double lagMs) {
		if (sliderH < 1.0 || hi - lo < sliderH) return;
		if (cur_.f.empty()) { cur_.lo = lo; cur_.hi = hi; cur_.start = sliderY; }
		dtMs = std::max(1.0, std::min(300.0, dtMs));
		cur_.f.push_back(Frame{ dtMs, fishY, std::max(0.0, std::min(60.0, lagMs)) });
		heights_.push_back(sliderH);
		add(real_, realMs_, dtMs, fishY, sliderY, sliderH, lo, hi);
	}

	// Ends the round and learns. Returns a report (ASCII); empty when the round was too short.
	std::string endRound() {
		if (realMs_ < 2000.0 || cur_.f.size() < 30) return std::string();
		finish(real_, realMs_);
		std::nth_element(heights_.begin(), heights_.begin() + heights_.size() / 2, heights_.end());
		cur_.sliderH = heights_[heights_.size() / 2];
		const Score model = replay(cur_, best_);
		traces_.push_back(cur_);
		while (traces_.size() > kMaxTraces) traces_.pop_front();
		++rounds_;
		std::ostringstream o;
		o << "[autotune] round=" << rounds_ << " inside=" << pct(real_.inside) << "% dev=" << pct(real_.dev / 100.0)
			<< "px (model " << pct(model.inside) << "% " << pct(model.dev / 100.0) << "px)";
		gap_ += 0.2 * (model.inside - real_.inside - gap_);
		lastReal_ = real_;
		lastModel_ = model;
		if (static_cast<int>(traces_.size()) < kMinTraces) {
			o << " | collecting " << traces_.size() << "/" << static_cast<int>(kMinTraces);
		} else if (std::fabs(gap_) > 0.12) {
			o << " | learning paused: the model does not match the game";
		} else if (learn()) {
			++updates_;
			o << " | UPDATED " << bestText();
		} else {
			o << " | no better setting";
		}
		save();
		return o.str();
	}

	const double* best() const { return best_; }
	int rounds() const { return rounds_; }
	int updates() const { return updates_; }
	const Score& lastReal() const { return lastReal_; }
	const Score& lastModel() const { return lastModel_; }
	std::string bestText() const {
		std::ostringstream o;
		o.precision(3);
		for (int i = 0; i < N; ++i) o << (i ? " " : "") << spec(i).name << "=" << best_[i];
		return o.str();
	}

	// Same decision rule as the live controller in vrc-fish.cpp. Updates prevDev through the caller.
	static bool decide(const Input& in, const double* p, const Fixed& c) {
		const double costPress = cost(in, p, c, true), costRelease = cost(in, p, c, false);
		bool hold = std::fabs(costPress - costRelease) < 0.5 ? in.holding : costPress < costRelease;
		if (c.reactive && in.hasPrevDev) {
			const double dev = in.fish - in.slider, absDev = std::fabs(dev);
			if (absDev > std::max(10.0, in.sliderH * p[REACT_DEV]) &&
				(absDev - std::fabs(in.prevDev)) / in.dtRatio > c.reactiveGrow) hold = dev < 0;
		}
		return hold;
	}

private:
	enum { kMinTraces = 5 };
	static const size_t kMaxTraces = 40;
	std::string path_;
	Fixed fixed_;
	double start_[N]{}, best_[N]{};
	std::deque<Trace> traces_;
	Trace cur_;
	std::vector<double> heights_;
	Score real_, lastReal_, lastModel_;
	double realMs_ = 0;
	int rounds_ = 0, updates_ = 0;
	double gap_ = 0;  // running model-minus-real difference of the inside ratio
	std::mt19937 rng_{ 20270101u };

	static int pct(double v) { return static_cast<int>(v * 100.0 + 0.5); }
	static double clampTo(int i, double v) {
		if (!(v == v)) v = spec(i).lo;
		v = std::max(spec(i).lo, std::min(spec(i).hi, v));
		return i == HORIZON ? std::floor(v + 0.5) : v;
	}
	static double limit(double v, double m) { return std::max(-m, std::min(m, v)); }

	static void add(Score& s, double& ms, double dt, double fish, double slider, double h, double lo, double hi) {
		const double target = std::max(lo + h / 2, std::min(hi - h / 2, fish));  // reachable position
		const double dev = std::fabs(slider - target);
		const bool in = std::fabs(slider - fish) <= h / 2;
		ms += dt;
		s.dev += dev * dt;
		s.inside += in ? dt : 0.0;
		s.loss += (dev / h + (in ? 0.0 : 1.0)) * dt;
	}
	static void finish(Score& s, double ms) {
		if (ms > 0) { s.dev /= ms; s.inside /= ms; s.loss /= ms; }
	}

	static double cost(const Input& in, const double* p, const Fixed& c, bool press) {
		const double drag = std::max(0.5, std::min(1.0, c.drag)), acc = press ? c.thrust : c.gravity;
		const double band = in.sliderH / 2 - in.sliderH * p[MARGIN];
		double sv = in.sliderVel, sy = in.slider, fy = in.fish, fv = in.fishVel, fa = in.fishAcc, sum = 0;
		const int horizon = static_cast<int>(p[HORIZON]);
		for (int i = 0; i < horizon; ++i) {
			sv = sv * drag + acc;
			sy += sv;
			if (sy < in.lo) { sy = in.lo; sv *= -0.8; } else if (sy > in.hi) { sy = in.hi; sv *= -0.8; }
			fv = (fv + fa) * p[FISH_DECAY];
			fy += fv;
			if (c.fishBounce) {
				if (fy < in.lo) { fy = in.lo; fv *= -0.5; fa = 0; } else if (fy > in.hi) { fy = in.hi; fv *= -0.5; fa = 0; }
			}
			sum += std::max(0.0, std::fabs(fy - sy) - band);
		}
		const double edge = std::min(sy - in.lo, in.hi - sy);
		if (c.boundaryZone > 0 && c.boundaryWeight > 0 && edge < c.boundaryZone)
			sum += std::fabs(sv) * (c.boundaryZone - edge) / c.boundaryZone * c.boundaryWeight;
		return sum;
	}

	// Plays the recorded fish movement with settings p and a simulated bar.
	Score replay(const Trace& t, const double* p) const {
		const Fixed& c = fixed_;
		const double base = c.baseDtMs, h = t.sliderH, lo = t.lo + h / 2, hi = t.hi - h / 2;
		const double g = c.gravity / (base * base), th = c.thrust / (base * base);
		double y = std::max(lo, std::min(hi, t.start)), v = 0, sv = 0, fv = 0, fa = 0, prevFv = 0;
		double prevS = 0, prevF = 0, prevDev = 0, ms = 0;
		bool hold = false, has = false;
		Score s;
		auto move = [&](double span) {
			while (span > 1e-9) {
				const double d = std::min(span, 7.0);
				v += (hold ? th : g) * d;
				y += v * d;
				if (y < lo) { y = lo; v *= -0.3; } else if (y > hi) { y = hi; v *= -0.3; }
				span -= d;
			}
		};
		for (size_t i = 0; i < t.f.size(); ++i) {
			const Frame& f = t.f[i];
			const double lag = std::min(f.lag, f.dt * 0.8);
			if (i) move(f.dt - lag);
			const double seen = std::floor(y + 0.5), r = f.dt / base;
			if (i) move(lag);
			if (has) {
				sv = limit(p[EMA] * (seen - prevS) / r + (1 - p[EMA]) * sv, c.sliderVelCap);
				fv = limit(p[EMA] * (f.fish - prevF) / r + (1 - p[EMA]) * fv, p[FISH_VEL_CAP]);
			}
			fa = limit(p[FISH_ACC_ALPHA] * (fv - prevFv) + (1 - p[FISH_ACC_ALPHA]) * fa, p[FISH_ACC_CAP]);
			prevFv = fv;
			const Input in{ f.fish, seen, h, sv, fv, fa, t.lo, t.hi, r, prevDev, hold, has };
			hold = decide(in, p, c);
			prevDev = f.fish - seen;
			prevS = seen;
			prevF = f.fish;
			has = true;
			add(s, ms, f.dt, f.fish, seen, h, t.lo, t.hi);
		}
		finish(s, ms);
		return s;
	}

	// Average loss per half (even / odd traces) so a change must help on both.
	void evaluate(const double* p, double out[2]) const {
		double sum[2] = { 0, 0 };
		int n[2] = { 0, 0 };
		for (size_t i = 0; i < traces_.size(); ++i) { sum[i & 1] += replay(traces_[i], p).loss; ++n[i & 1]; }
		for (int k = 0; k < 2; ++k) out[k] = n[k] ? sum[k] / n[k] : 0;
	}

	bool learn() {
		double now[2];
		evaluate(best_, now);
		const double before = now[0] + now[1];
		double p[N], top[N];
		std::copy(best_, best_ + N, top);
		std::uniform_int_distribution<int> pick(0, N - 1), amount(1, 3), flip(0, 1);
		for (int k = 0; k < 120; ++k) {
			std::copy(top, top + N, p);
			const int changes = 1 + flip(rng_);
			for (int c = 0; c < changes; ++c) {
				const int i = pick(rng_);
				p[i] = clampTo(i, p[i] + spec(i).step * amount(rng_) * (flip(rng_) ? 1 : -1));
			}
			double e[2];
			evaluate(p, e);
			if (e[0] < now[0] && e[1] < now[1]) {
				std::copy(p, p + N, top);
				now[0] = e[0];
				now[1] = e[1];
			}
		}
		if (now[0] + now[1] > before * 0.99) return false;  // ignore gains below 1%
		std::copy(top, top + N, best_);
		return true;
	}

	void save() const {
		const std::string tmp = path_ + ".tmp";
		{
			std::ofstream f(tmp.c_str(), std::ios::trunc);
			if (!f) return;
			f.precision(8);
			f << "autotune 2\n" << rounds_ << " " << updates_ << "\n";
			for (int i = 0; i < N; ++i) f << spec(i).name << " " << start_[i] << " " << best_[i] << "\n";
			f << traces_.size() << "\n";
			for (size_t i = 0; i < traces_.size(); ++i) {
				const Trace& t = traces_[i];
				f << t.sliderH << " " << t.lo << " " << t.hi << " " << t.start << " " << t.f.size() << "\n";
				for (size_t k = 0; k < t.f.size(); ++k) f << t.f[k].dt << " " << t.f[k].fish << " " << t.f[k].lag << "\n";
			}
			if (!f) return;
		}
		std::remove(path_.c_str());
		std::rename(tmp.c_str(), path_.c_str());
	}
	bool load() {
		std::ifstream f(path_.c_str());
		std::string tag;
		int version = 0, rounds = 0, updates = 0;
		if (!(f >> tag >> version >> rounds >> updates) || tag != "autotune" || version != 2) return false;
		double b[N];
		for (int i = 0; i < N; ++i) {
			std::string name;
			double from = 0;
			if (!(f >> name >> from >> b[i]) || name != spec(i).name) return false;
		}
		size_t count = 0;
		if (!(f >> count) || count > kMaxTraces) return false;
		std::deque<Trace> traces;
		for (size_t i = 0; i < count; ++i) {
			Trace t;
			size_t n = 0;
			if (!(f >> t.sliderH >> t.lo >> t.hi >> t.start >> n) || n > 100000 || t.sliderH < 1) return false;
			t.f.resize(n);
			for (size_t k = 0; k < n; ++k)
				if (!(f >> t.f[k].dt >> t.f[k].fish >> t.f[k].lag) || t.f[k].dt < 1) return false;
			traces.push_back(t);
		}
		for (int i = 0; i < N; ++i) best_[i] = clampTo(i, b[i]);
		traces_.swap(traces);
		rounds_ = rounds;
		updates_ = updates;
		return true;
	}
};
