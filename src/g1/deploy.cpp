#include "g1/deploy.h"
#include <cmath>
#include <yaml.h>
#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <set>
#include <sstream>
#include <stdexcept>

namespace g1 {
namespace fs = std::filesystem;
namespace {
// Deployment files use YAML mappings and scalars. libyaml handles quoting, comments and flow style.
struct Node {
    std::map<std::string, Node> children;
    std::string value;
    bool mapping = false;
    const std::string& field(const std::string& key) const {
        const auto it = children.find(key);
        if (it == children.end() || it->second.mapping || it->second.value.empty())
            throw std::runtime_error("expected a nonempty YAML value for " + key);
        return it->second.value;
    }
    void keys(std::initializer_list<std::string> allowed) const {
        if (!mapping) throw std::runtime_error("expected a YAML mapping");
        for (const auto& [key, child] : children) {
            if (std::find(allowed.begin(), allowed.end(), key) == allowed.end())
                throw std::runtime_error("unknown YAML key: " + key);
        }
    }
};
Node read_node(yaml_document_t& doc, yaml_node_t* raw, int depth) {
    if (!raw || depth > 4) throw std::runtime_error("invalid YAML nesting");
    Node node;
    if (raw->type == YAML_SCALAR_NODE) {
        node.value.assign(reinterpret_cast<const char*>(raw->data.scalar.value), raw->data.scalar.length);
    } else if (raw->type == YAML_MAPPING_NODE) {
        node.mapping = true;
        for (auto p = raw->data.mapping.pairs.start; p < raw->data.mapping.pairs.top; ++p) {
            auto key = read_node(doc, yaml_document_get_node(&doc, p->key), depth + 1);
            if (key.mapping || key.value.empty()) throw std::runtime_error("expected a YAML key");
            auto value = read_node(doc, yaml_document_get_node(&doc, p->value), depth + 1);
            if (!node.children.emplace(key.value, std::move(value)).second)
                throw std::runtime_error("duplicate YAML key: " + key.value);
        }
    } else {
        throw std::runtime_error("expected YAML mapping or scalar");
    }
    return node;
}
Node yaml(const fs::path& path) {
    std::ifstream file(path);
    if (!file) throw std::runtime_error("cannot open " + path.string());
    const std::string source{std::istreambuf_iterator<char>(file), {}};
    yaml_parser_t parser;
    if (!yaml_parser_initialize(&parser)) throw std::bad_alloc();
    const std::unique_ptr<yaml_parser_t, decltype(&yaml_parser_delete)> cleanup(&parser, yaml_parser_delete);
    yaml_parser_set_input_string(&parser, reinterpret_cast<const unsigned char*>(source.data()), source.size());
    auto document = [&](yaml_document_t& doc) {
        if (!yaml_parser_load(&parser, &doc))
            throw std::runtime_error(path.string() + ":" + std::to_string(parser.problem_mark.line + 1) +
                                     ": " + parser.problem);
        return std::unique_ptr<yaml_document_t, decltype(&yaml_document_delete)>(&doc, yaml_document_delete);
    };
    yaml_document_t doc{}, next{};
    const auto first = document(doc);
    const auto last = document(next);
    if (yaml_document_get_root_node(&next)) throw std::runtime_error("expected one document in " + path.string());
    return read_node(doc, yaml_document_get_root_node(&doc), 0);
}

fs::path resolve_package(const fs::path& root, fs::path id, bool motion) {
    const auto packages = root / "robots/g1/policy";
    if (!id.has_filename()) id = id.parent_path();
    if (id.empty()) throw std::runtime_error("empty policy path");
    if (*id.begin() == "." || *id.begin() == "..") id = fs::absolute(id).lexically_normal();
    if (motion && id == "wx145") id = "motion_tracking/motion_wx145_stable_v2_20000";
    if (!motion && id.extension() == ".pt") id.replace_extension(".onnx");
    for (const auto& candidate : {packages / id, id, root / id}) {
        if (fs::exists(candidate)) return fs::canonical(candidate);
    }
    // Resolve the former policy/<name>/ location after relocating the package.
    if (id.is_absolute()) id = id.lexically_relative(fs::absolute(root));
    if (*id.begin() == "policy") id = id.lexically_relative("policy");
    if (!id.has_parent_path() || (id.has_extension() && id.parent_path() == id.stem())) {
        const auto name = id.has_extension() ? id.stem() : id.filename();
        fs::path match;
        for (const auto& family : fs::directory_iterator(packages)) {
            const auto dir = family.path() / name;
            const auto path = id.has_extension() ? dir / id.filename() : dir;
            if (!fs::exists(path)) continue;
            if (!match.empty()) throw std::runtime_error("ambiguous policy name: " + id.string());
            match = fs::canonical(path);
        }
        if (!match.empty()) return match;
        const auto legacy = root / "simulate/motions" / id;
        if (motion && fs::is_directory(legacy)) return fs::canonical(legacy);
    }
    throw std::runtime_error("unknown policy package: " + id.string());
}

fs::path profile(const fs::path& root, const fs::path& bundle, const fs::path& fallback) {
    const auto manifest = bundle / "policy.yaml";
    fs::path config = fallback;
    if (fs::exists(manifest)) {
        const auto info = yaml(manifest);
        info.keys({"config"});
        config = info.field("config");
    }
    return root / "robots/g1/config" / config;
}

KeyboardConfig keyboard_config(const Node& profile, PolicyKind kind, const fs::path& path) {
    KeyboardConfig result;
    const auto limits = policy_limits(kind);
    if (uses_tienkung_control(kind)) {
        result.backward = limits.backward;
        result.positive[1] = limits.lateral;
        result.step = {0.05f, 0.05f, 0.10f};
    }
    const auto entry = profile.children.find("keyboard");
    if (entry == profile.children.end()) return result;
    const auto& keys = entry->second;
    keys.keys({"forward", "backward", "lateral", "yaw", "forward_step", "lateral_step", "yaw_step"});
    auto read = [&](const char* name, float& value, bool step = false) {
        if (!keys.children.count(name)) return;
        std::istringstream input(keys.field(name));
        std::string extra;
        if (!(input >> value) || input >> extra || !std::isfinite(value) ||
            value < 0 || (step && value == 0))
            throw std::runtime_error("invalid keyboard." + std::string(name) + " in " + path.string());
    };
    read("forward", result.positive[0]);
    read("backward", result.backward);
    read("lateral", result.positive[1]);
    read("yaw", result.positive[2]);
    read("forward_step", result.step[0], true);
    read("lateral_step", result.step[1], true);
    read("yaw_step", result.step[2], true);
    const auto validate = [&](const char* axis, float requested, float maximum) {
        if (requested > maximum) {
            std::ostringstream error;
            error << "keyboard." << axis << "=" << requested << " exceeds "
                  << profile.field("algorithm") << " limit " << maximum << " in " << path;
            throw std::runtime_error(error.str());
        }
    };
    validate("forward", result.positive[0], limits.forward);
    validate("backward", result.backward, limits.backward);
    validate("lateral", result.positive[1], limits.lateral);
    validate("yaw", result.positive[2], limits.yaw);
    return result;
}

PolicyFiles load_loco(const fs::path& root, const std::string& selection) {
    auto model = resolve_package(root, selection, false);
    if (fs::is_directory(model)) model /= model.filename().string() + ".onnx";
    if ((model.extension() != ".onnx" && model.extension() != ".engine") || !fs::is_regular_file(model))
        throw std::runtime_error("expected a locomotion model: " + model.string());
    const auto name = model.stem().string();
    const auto fallback = name.rfind("amp_guard_", 0) == 0 ? "amp_guard/default.yaml" :
                          name.rfind("tienkung_v9_", 0) == 0 ? "tienkung/v9.yaml" :
                          name.rfind("sac-phase_", 0) == 0 ? "sac/phase.yaml" : "sac/default.yaml";
    const auto path = profile(root, model.parent_path(), fallback);
    const auto config = yaml(path);
    config.keys({"algorithm", "joints", "scene", "keyboard"});
    const std::map<std::string, PolicyKind> kinds{{"sac", PolicyKind::sac}, {"sac_phase", PolicyKind::sac_phase},
                                                  {"amp_guard", PolicyKind::amp_guard},
                                                  {"tienkung_v9", PolicyKind::tienkung_v9}};
    const auto kind = kinds.find(config.field("algorithm"));
    if (kind == kinds.end()) throw std::runtime_error("unsupported locomotion algorithm in " + path.string());
    const auto models = root / "simulate/models";
    auto joints = path.parent_path() / config.field("joints");
    auto scene = models / config.field("scene");
    const auto specific = model.parent_path() / (name + ".joints.tsv");
    if (fs::exists(specific) || fs::exists(models / (name + ".xml"))) {
        joints = specific;
        scene = models / (name + ".xml");
    }
    auto fixture = model;
    fixture.replace_extension(".parity.tsv");
    for (const auto& required : {joints, scene, fixture})
        if (!fs::is_regular_file(required)) throw std::runtime_error("missing policy asset: " + required.string());
    return {model, fixture, kind->second, joints, scene, keyboard_config(config, kind->second, path)};
}

uint16_t gamepad_mask(const std::string& chord) {
    using namespace buttons;
    static const std::map<std::string, uint16_t> masks{
        {"R2+X", r2|x}, {"R2+Y", r2|y}, {"R2+B", r2|b},
        {"L2+X", l2|x}, {"L2+Y", l2|y}, {"L2+A", l2|a}};
    const auto it = masks.find(chord);
    if (it == masks.end()) throw std::runtime_error("invalid or reserved gamepad binding: " + chord);
    return it->second;
}

void select_motion(const fs::path& root, const fs::path& bundle, bool simulation, MotionSlot& slot) {
    if (!fs::is_directory(bundle)) {
        if (bundle.extension() != ".conf") throw std::runtime_error("expected a motion bundle or gesture .conf");
        slot.parameters = bundle;
        return;
    }
    const auto config = yaml(profile(root, bundle, "motion_tracking/default.yaml"));
    const auto& algo = config.field("algorithm");
    if (algo == "gesture") {
        config.keys({"algorithm", "parameters"});
        slot.parameters = bundle / config.field("parameters");
    } else if (algo == "motion_tracking") {
        config.keys({"algorithm", "model", "reference"});
        const auto registry = fs::canonical(root / "robots/g1/policy");
        const auto relative = bundle.lexically_relative(registry);
        if (!simulation && (relative.empty() || *relative.begin() == ".."
                            || !fs::is_regular_file(bundle / "policy.yaml"))) {
            throw std::runtime_error("raw simulation motion is unavailable for hardware: " + bundle.string());
        }
        slot.model = bundle / config.field("model");
        slot.reference = bundle / config.field("reference");
    } else {
        throw std::runtime_error("expected a motion algorithm in " + bundle.string());
    }
}

std::string configured_selection(const fs::path& config, const std::string& id) {
    const fs::path path(id);
    if (!path.empty() && (*path.begin() == "." || *path.begin() == ".."))
        return fs::absolute(config.parent_path() / path).lexically_normal().string();
    return id;
}

std::string legacy_button(const fs::path& file) {
    std::ifstream stream(file);
    std::string line;
    while (std::getline(stream, line)) {
        std::istringstream fields(line);
        std::string key, value;
        if (fields >> key >> std::quoted(value) && key == "remote_button") return "R2+" + value;
    }
    return "R2+X";
}
}  // namespace

LaunchOptions parse_launch_options(int& argc, char** argv) {
    LaunchOptions options;
    int remaining = 1;
    for (int i = 1; i < argc; ++i) {
        const std::string flag = argv[i];
        if (flag != "--policy" && flag != "--config" && flag != "--motion") {
            argv[remaining++] = argv[i];
            continue;
        }
        if (++i == argc || !*argv[i] || std::string_view(argv[i]).rfind("--", 0) == 0)
            throw std::runtime_error("missing value for " + flag);
        const std::string value = argv[i];
        if (flag == "--motion") {
            const auto split = value.find('=');
            const auto slot = split == value.npos ? "primary" : value.substr(0, split);
            const auto id = split == value.npos ? value : value.substr(split + 1);
            if (slot.empty() || id.empty() || !options.motions.emplace(slot, id).second)
                throw std::runtime_error("invalid or duplicate --motion slot: " + slot);
        } else {
            auto& dest = flag == "--config" ? options.config : options.policy;
            if (!dest.empty()) throw std::runtime_error("duplicate " + flag);
            dest = value;
        }
    }
    argc = remaining;
    argv[argc] = nullptr;
    return options;
}

UnitreeSimulationPolicies load_unitree_proxy(const fs::path& root) {
    const auto path = root / "robots/g1/config/unitree/default.yaml";
    const auto profile = yaml(path);
    profile.keys({"recovery_policy", "simulation_policy"});
    auto recovery = load_loco(root, configured_selection(path, profile.field("recovery_policy")));
    if (recovery.kind != PolicyKind::amp_guard)
        throw std::runtime_error("expected an AMP Guard recovery_policy in " + path.string());
    auto proxy = load_loco(root, configured_selection(path, profile.field("simulation_policy")));
    if (proxy.kind != PolicyKind::sac && proxy.kind != PolicyKind::sac_phase)
        throw std::runtime_error("expected a SAC simulation_policy in " + path.string());
    return {recovery, proxy};
}

Deployment load_deployment(const fs::path& root, const LaunchOptions& options, bool simulation) {
    const fs::path file = options.config.empty() ? root / "robots/g1/config/deploy.yaml" : fs::path(options.config);
    const auto doc = yaml(file);
    doc.keys({"loco", "motion"});
    if (!doc.children.count("loco")) throw std::runtime_error("missing loco in " + file.string());
    const auto& loco = doc.children.at("loco");
    loco.keys({"policy"});
    const auto default_loco = configured_selection(file, loco.field("policy"));
    Deployment config{load_loco(root, options.policy.empty() ? default_loco : options.policy), {}};
    auto overrides = options.motions;
    const auto* legacy = std::getenv("G1_GESTURE_CONFIG");
    const bool legacy_mode = legacy && *legacy && options.config.empty() && options.motions.empty();
    std::set<char> keys;
    std::set<uint16_t> masks;
    if (auto motion = doc.children.find("motion"); motion != doc.children.end()) {
        if (!motion->second.mapping) throw std::runtime_error("motion must be a mapping");
        for (const auto& [name, entry] : motion->second.children) {
            if (legacy_mode && name != "primary") continue;
            entry.keys({"policy", "gamepad", "keyboard"});
            std::string selection = configured_selection(file, entry.field("policy"));
            std::string pad = entry.field("gamepad");
            auto replace = overrides.find(name);
            if (replace != overrides.end()) {
                selection = replace->second;
                overrides.erase(replace);
            } else if (legacy_mode) {
                const auto old_config = fs::absolute(root / "config").lexically_normal();
                auto path = fs::absolute(legacy).lexically_normal();
                if (path == old_config / "gesture_example/gesture.conf" && !fs::exists(path))
                    path = root / "robots/g1/policy/gesture/gesture_example/gesture.conf";
                const auto alias = fs::absolute(root / "robots/g1/config/motion_tracking/wx145_motion.conf");
                if (path == old_config / "wx145_motion.conf" || path == alias.lexically_normal()) {
                    selection = "wx145";
                } else {
                    selection = path.string();
                    pad = legacy_button(path);
                }
            }
            const auto& key = entry.field("keyboard");
            if (key.size() != 1 || key[0] < 'A' || key[0] > 'Z' ||
                std::string("WASDQEL").find(key[0]) != std::string::npos ||
                (simulation && key[0] == 'P') || !keys.insert(key[0]).second)
                throw std::runtime_error("invalid, reserved or duplicate keyboard binding: " + key);
            const auto mask = gamepad_mask(pad);
            if (!masks.insert(mask).second) throw std::runtime_error("duplicate gamepad binding: " + pad);
            MotionSlot slot{name, pad, key[0], mask, {}, {}, {}};
            select_motion(root, resolve_package(root, selection, true), simulation, slot);
            config.motions.push_back(std::move(slot));
        }
    }
    if (!overrides.empty()) throw std::runtime_error("unknown motion slot: " + overrides.begin()->first);
    return config;
}

int Deployment::gamepad_slot(uint16_t pressed) const {
    int slot = -1;
    for (std::size_t i = 0; i < motions.size(); ++i) {
        if ((pressed & motions[i].mask) == motions[i].mask) {
            if (slot >= 0) return -1;
            slot = static_cast<int>(i);
        }
    }
    return slot;
}

bool Deployment::uses_tracking() const {
    return std::any_of(motions.begin(), motions.end(), [](const auto& m) { return m.tracking(); });
}
}
