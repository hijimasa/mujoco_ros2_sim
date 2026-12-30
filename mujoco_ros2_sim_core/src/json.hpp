// A small JSON reader, for the files the simulator reads (scene JSON, simulation_resources.json).
// Internal to this package.
#pragma once

#include <cctype>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace mujoco_sim
{
namespace json
{

struct Json
{
  enum Type { Null, Bool, Number, String, Array, Object } type{Null};
  bool                        boolean{false};
  double                      number{0.0};
  std::string                 string;
  std::vector<Json>           array;
  std::map<std::string, Json> object;

  const Json *get(const std::string &key) const
  {
    const auto it = object.find(key);
    return (type == Object && it != object.end()) ? &it->second : nullptr;
  }
};

class JsonReader
{
public:
  explicit JsonReader(const std::string &text) : text_(text) {}
  Json read()
  {
    Json value = readValue();
    skipSpace();
    if (at_ != text_.size())
    {
      fail("something after the end");
    }
    return value;
  }

private:
  [[noreturn]] void fail(const std::string &what) const
  {
    throw std::runtime_error(what + " at character " + std::to_string(at_));
  }
  void skipSpace()
  {
    while (at_ < text_.size() && std::isspace(static_cast<unsigned char>(text_[at_])))
    {
      ++at_;
    }
  }
  bool take(const char *word)
  {
    const size_t n = std::char_traits<char>::length(word);
    if (text_.compare(at_, n, word) == 0)
    {
      at_ += n;
      return true;
    }
    return false;
  }
  Json readValue()
  {
    skipSpace();
    if (at_ >= text_.size())
    {
      fail("the text ends");
    }
    Json       value;
    const char c = text_[at_];
    if (c == '{')
    {
      ++at_;
      value.type = Json::Object;
      skipSpace();
      if (at_ < text_.size() && text_[at_] == '}')
      {
        ++at_;
        return value;
      }
      while (true)
      {
        skipSpace();
        const std::string key = readString();
        skipSpace();
        if (at_ >= text_.size() || text_[at_++] != ':')
        {
          fail("no ':' after a key");
        }
        value.object[key] = readValue();
        skipSpace();
        if (at_ < text_.size() && text_[at_] == ',')
        {
          ++at_;
          continue;
        }
        if (at_ < text_.size() && text_[at_] == '}')
        {
          ++at_;
          return value;
        }
        fail("no ',' or '}' in an object");
      }
    }
    if (c == '[')
    {
      ++at_;
      value.type = Json::Array;
      skipSpace();
      if (at_ < text_.size() && text_[at_] == ']')
      {
        ++at_;
        return value;
      }
      while (true)
      {
        value.array.push_back(readValue());
        skipSpace();
        if (at_ < text_.size() && text_[at_] == ',')
        {
          ++at_;
          continue;
        }
        if (at_ < text_.size() && text_[at_] == ']')
        {
          ++at_;
          return value;
        }
        fail("no ',' or ']' in an array");
      }
    }
    if (c == '"')
    {
      value.type   = Json::String;
      value.string = readString();
      return value;
    }
    if (take("true"))
    {
      value.type    = Json::Bool;
      value.boolean = true;
      return value;
    }
    if (take("false"))
    {
      value.type = Json::Bool;
      return value;
    }
    if (take("null"))
    {
      return value;
    }
    char        *end   = nullptr;
    const double number = std::strtod(text_.c_str() + at_, &end);
    if (end == text_.c_str() + at_)
    {
      fail("not a value");
    }
    at_          = static_cast<size_t>(end - text_.c_str());
    value.type   = Json::Number;
    value.number = number;
    return value;
  }
  std::string readString()
  {
    if (at_ >= text_.size() || text_[at_] != '"')
    {
      fail("no string where one is expected");
    }
    ++at_;
    std::string out;
    while (at_ < text_.size() && text_[at_] != '"')
    {
      char c = text_[at_++];
      if (c == '\\' && at_ < text_.size())
      {
        const char e = text_[at_++];
        c            = e == 'n' ? '\n' : e == 't' ? '\t' : e == 'r' ? '\r' : e == 'b' ? '\b' : e == 'f' ? '\f' : e;
        if (e == 'u')  // kept as it is written: names and paths here are plain
        {
          out += "\\u";
          continue;
        }
      }
      out += c;
    }
    if (at_ >= text_.size())
    {
      fail("a string does not end");
    }
    ++at_;
    return out;
  }

  const std::string &text_;
  size_t             at_{0};
};

inline bool numbers(const Json *value, size_t count, std::vector<double> &out)
{
  out.clear();
  if (!value || value->type != Json::Array || value->array.size() < count)
  {
    return false;
  }
  for (const Json &v : value->array)
  {
    out.push_back(v.type == Json::Number ? v.number : 0.0);
  }
  return true;
}

}  // namespace json
}  // namespace mujoco_sim
