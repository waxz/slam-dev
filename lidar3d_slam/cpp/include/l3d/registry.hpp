// Name -> factory registry, one table per module kind (the plugin mechanism of
// the 2-D framework's slam_modular.cc).
#pragma once
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace l3d {
struct Params {
  std::map<std::string, double> num;
  std::map<std::string, std::string> str;
  double get(const std::string &k, double d) const {
    auto it = num.find(k);
    return it == num.end() ? d : it->second;
  }
  std::string gets(const std::string &k, const std::string &d) const {
    auto it = str.find(k);
    return it == str.end() ? d : it->second;
  }
  // "key=value" (a number when it parses as one)
  void set(const std::string &kv) {
    const auto p = kv.find('=');
    if (p == std::string::npos)
      throw std::runtime_error("expected key=value: " + kv);
    const std::string k = kv.substr(0, p), v = kv.substr(p + 1);
    try {
      size_t used = 0;
      const double x = std::stod(v, &used);
      if (used == v.size()) {
        num[k] = x;
        return;
      }
    } catch (...) {
    }
    str[k] = v;
  }
  // a configuration file: one key=value per line, # starts a comment
  void load(const std::string &path) {
    std::ifstream f(path);
    if (!f)
      throw std::runtime_error("cannot open " + path);
    for (std::string line; std::getline(f, line);) {
      line = line.substr(0, line.find('#'));
      const auto a = line.find_first_not_of(" \t\r");
      if (a != std::string::npos)
        set(line.substr(a, line.find_last_not_of(" \t\r") - a + 1));
    }
  }
};

template <class I> class Registry {
public:
  using Factory = std::function<std::unique_ptr<I>(const Params &)>;
  static Registry &get() {
    static Registry r;
    return r;
  }
  bool add(const std::string &name, Factory f) {
    f_[name] = std::move(f);
    return true;
  }
  std::unique_ptr<I> build(const std::string &name,
                           const Params &p = {}) const {
    auto it = f_.find(name);
    if (it == f_.end()) {
      std::string have;
      for (auto &kv : f_)
        have += " " + kv.first;
      throw std::runtime_error("no module '" + name + "'; have:" + have);
    }
    return it->second(p);
  }
  std::vector<std::string> names() const {
    std::vector<std::string> n;
    for (auto &kv : f_)
      n.push_back(kv.first);
    return n;
  }

private:
  std::map<std::string, Factory> f_;
};
#define L3D_CAT2(a, b) a##b
#define L3D_CAT(a, b) L3D_CAT2(a, b)
// L3D_REGISTER(IMatcher, "p2plane", PointToPlaneICP): the class has a
// constructor from `const Params&`
#define L3D_REGISTER(Iface, name, Cls)                                         \
  static const bool L3D_CAT(l3d_reg_, __COUNTER__) =                           \
      ::l3d::Registry<Iface>::get().add(                                       \
          name, [](const ::l3d::Params &p) -> std::unique_ptr<Iface> {         \
            return std::make_unique<Cls>(p);                                   \
          })
} // namespace l3d
