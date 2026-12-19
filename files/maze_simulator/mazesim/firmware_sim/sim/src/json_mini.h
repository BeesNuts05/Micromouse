// Tiny JSON reader (enough for maze files).
#pragma once
#include <map>
#include <stdexcept>
#include <string>
#include <vector>
#include <cstdlib>
namespace jm {
struct Value {
  enum T { Null, Num, Str, Arr, Obj, Bool } t = Null;
  double n = 0; std::string s; bool b = false;
  std::vector<Value> arr; std::map<std::string, Value> obj;
  double num(double def = 0) const { return t == Num ? n : def; }
  std::string str(const std::string& def = "") const { return t == Str ? s : def; }
  const Value& operator[](const std::string& k) const {
    static Value none; auto it = obj.find(k); return it == obj.end() ? none : it->second; }
};
struct Parser {
  const std::string& s; size_t i = 0;
  explicit Parser(const std::string& x) : s(x) {}
  void ws() { while (i < s.size() && (s[i] == ' ' || s[i] == '\n' || s[i] == '\r' || s[i] == '\t')) i++; }
  Value parse() {
    ws(); if (i >= s.size()) throw std::runtime_error("eof");
    char c = s[i]; Value v;
    if (c == '{') { i++; v.t = Value::Obj; ws(); if (s[i] == '}') { i++; return v; }
      for (;;) { ws(); Value k = parse(); ws(); if (s[i++] != ':') throw std::runtime_error(":");
        v.obj[k.s] = parse(); ws(); if (s[i] == ',') { i++; continue; } if (s[i++] != '}') throw std::runtime_error("}"); break; }
      return v; }
    if (c == '[') { i++; v.t = Value::Arr; ws(); if (s[i] == ']') { i++; return v; }
      for (;;) { v.arr.push_back(parse()); ws(); if (s[i] == ',') { i++; continue; } if (s[i++] != ']') throw std::runtime_error("]"); break; }
      return v; }
    if (c == '"') { i++; v.t = Value::Str; while (i < s.size() && s[i] != '"') { if (s[i] == '\\') i++; v.s += s[i++]; } i++; return v; }
    if (s.compare(i, 4, "true") == 0) { i += 4; v.t = Value::Bool; v.b = true; return v; }
    if (s.compare(i, 5, "false") == 0) { i += 5; v.t = Value::Bool; return v; }
    if (s.compare(i, 4, "null") == 0) { i += 4; return v; }
    char* end; v.n = strtod(s.c_str() + i, &end); if (end == s.c_str() + i) throw std::runtime_error("num");
    i = end - s.c_str(); v.t = Value::Num; return v;
  }
};
inline Value parse(const std::string& s) { Parser p(s); return p.parse(); }
}  // namespace jm
