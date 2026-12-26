#pragma once
// The learned driver's network: a small multilayer perceptron read from the plain-text file
// training/export.py writes (format in its docstring). act() gives what export.policy_act gives:
// x = clip((obs - mean) / std, -clip, clip), each layer y = act(W x + b), the 2 outputs clipped
// to [-1, 1]. Computed in double, like the Python, so the two agree to 1e-5.
#include "rl_observation.hpp"

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <fstream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

class Mlp {
  public:
    static constexpr int kActions = 2;

    /// The network in `path`, or nullopt with `error` saying what is wrong with the file.
    static std::optional<Mlp> load(const std::string& path, std::string& error) {
        std::ifstream in(path);
        if (!in) {
            error = path + ": cannot open";
            return std::nullopt;
        }
        Mlp m;
        int line_no = 0;
        std::string line;
        auto fail = [&](const std::string& why) {
            error = path + ":" + std::to_string(line_no) + ": " + why;
            return std::nullopt;
        };
        auto next = [&]() {
            ++line_no;
            return static_cast<bool>(std::getline(in, line));
        };
        // Reads exactly n numbers from the line after `tag` (empty: the whole line).
        auto numbers = [&](const std::string& tag, int n, Eigen::VectorXd& out) {
            if (!next()) {
                return false;
            }
            std::istringstream s(line);
            std::string word;
            if (!tag.empty() && (!(s >> word) || word != tag)) {
                return false;
            }
            out.resize(n);
            for (int k = 0; k < n; ++k) {
                if (!(s >> out[k])) {
                    return false;
                }
            }
            return !(s >> word); // nothing left over
        };

        if (!next() || line != "mlp 1") {
            return fail("not an 'mlp 1' network file");
        }
        Eigen::VectorXd clip;
        if (!numbers("obs_mean", kRlObservation, m.mean_) ||
            !numbers("obs_std", kRlObservation, m.std_) || !numbers("obs_clip", 1, clip)) {
            return fail("expected obs_mean, obs_std (92 values each) and obs_clip");
        }
        if ((m.std_.array() <= 0).any() || !(clip[0] > 0)) {
            return fail("obs_std and obs_clip must be above zero");
        }
        m.clip_ = clip[0];
        int inputs = kRlObservation;
        while (next()) {
            if (line.empty()) {
                continue;
            }
            std::istringstream s(line);
            std::string tag, act, rest;
            int rows = 0, cols = 0;
            if (!(s >> tag >> rows >> cols >> act) || tag != "layer" || (s >> rest)) {
                return fail("expected 'layer <rows> <cols> tanh|none'");
            }
            if (act != "tanh" && act != "none") {
                return fail("unknown activation '" + act + "'");
            }
            if (cols != inputs || rows <= 0 || rows > 4096) {
                return fail("layer takes " + std::to_string(cols) +
                            " inputs, the one before gives " + std::to_string(inputs));
            }
            Layer layer{Eigen::MatrixXd(rows, cols), Eigen::VectorXd(), act == "tanh"};
            Eigen::VectorXd row;
            for (int r = 0; r < rows; ++r) {
                if (!numbers("", cols, row)) {
                    return fail("expected a row of " + std::to_string(cols) + " weights");
                }
                layer.w.row(r) = row.transpose();
            }
            if (!numbers("", rows, layer.b)) {
                return fail("expected " + std::to_string(rows) + " biases");
            }
            m.layers_.push_back(std::move(layer));
            inputs = rows;
        }
        if (m.layers_.empty() || inputs != kActions) {
            return fail("the last layer must give " + std::to_string(kActions) + " outputs");
        }
        error.clear();
        return m;
    }

    std::array<float, kActions> act(const std::array<float, kRlObservation>& obs) const {
        Eigen::VectorXd x(kRlObservation);
        for (int k = 0; k < kRlObservation; ++k) {
            x[k] = obs[static_cast<std::size_t>(k)];
        }
        x = ((x - mean_).array() / std_.array()).cwiseMax(-clip_).cwiseMin(clip_).matrix();
        for (const Layer& layer : layers_) {
            x = layer.w * x + layer.b;
            if (layer.tanh) {
                x = x.array().tanh().matrix();
            }
        }
        return {static_cast<float>(std::clamp(x[0], -1.0, 1.0)),
                static_cast<float>(std::clamp(x[1], -1.0, 1.0))};
    }

  private:
    struct Layer {
        Eigen::MatrixXd w;
        Eigen::VectorXd b;
        bool tanh;
    };
    Mlp() = default;
    Eigen::VectorXd mean_, std_;
    double clip_ = 0;
    std::vector<Layer> layers_;
};
