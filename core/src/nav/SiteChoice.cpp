#include "deorb/core/nav/SiteChoice.h"

#include <cctype>
#include <istream>
#include <ostream>
#include <sstream>
#include <string>

namespace deorb {
namespace nav {

namespace {

// A JSON reader for one flat object, written here rather than taken from a
// library.
//
// Release principle 1 is zero external dependencies, and it is not a slogan: a
// version mismatch in a shared library is a leading cause of Orbiter add-ons
// failing to load at all. A dependency for reading two fields would be an
// absurd price for that risk.
//
// It handles what this file needs and refuses the rest with a message rather
// than a guess: an object of key-value pairs where a value is a string, a
// number, a boolean or null. Nested objects and arrays are SKIPPED rather than
// parsed, so a future field can be added without this refusing to load.

struct Reader {
  const std::string &text;
  std::size_t at = 0;
  std::string error;

  explicit Reader(const std::string &t) : text(t) {}

  bool done() const { return at >= text.size(); }
  char peek() const { return at < text.size() ? text[at] : '\0'; }

  void skipSpace() {
    while (at < text.size()) {
      const char c = text[at];
      if (std::isspace(static_cast<unsigned char>(c))) {
        ++at;
        continue;
      }
      // Comments, which strict JSON does not have. See the header for why.
      if (c == '#' || (c == '/' && at + 1 < text.size() && text[at + 1] == '/')) {
        while (at < text.size() && text[at] != '\n') ++at;
        continue;
      }
      break;
    }
  }

  bool expect(char c) {
    skipSpace();
    if (peek() != c) {
      error = std::string("expected '") + c + "' at character " + std::to_string(at + 1);
      return false;
    }
    ++at;
    return true;
  }

  bool readString(std::string &out) {
    if (!expect('"')) return false;
    out.clear();
    while (at < text.size()) {
      const char c = text[at++];
      if (c == '"') return true;
      if (c == '\\' && at < text.size()) {
        const char e = text[at++];
        switch (e) {
          case 'n': out.push_back('\n'); break;
          case 't': out.push_back('\t'); break;
          case 'r': out.push_back('\r'); break;
          // Everything else escapes to itself, which covers \" and \\ and is
          // harmless for the rest. \u is not supported and says so.
          case 'u':
            error = "\\u escapes are not supported in this file";
            return false;
          default: out.push_back(e); break;
        }
        continue;
      }
      out.push_back(c);
    }
    error = "unterminated string";
    return false;
  }

  // Reads a value and reports what it was. Numbers come back through `number`,
  // strings through `text_out`; anything else is consumed and ignored.
  bool readValue(std::string &textOut, double &number, bool &isString, bool &isNumber) {
    isString = isNumber = false;
    skipSpace();
    const char c = peek();
    if (c == '"') {
      isString = true;
      return readString(textOut);
    }
    if (c == '{' || c == '[') {
      // Skipped, not parsed. Depth counted so a nested object cannot end the
      // outer one early, and strings inside it are stepped over so a brace in
      // a string cannot either.
      const char close = c == '{' ? '}' : ']';
      int depth = 0;
      while (at < text.size()) {
        const char d = text[at];
        if (d == '"') {
          std::string ignored;
          if (!readString(ignored)) return false;
          continue;
        }
        ++at;
        if (d == '{' || d == '[') ++depth;
        else if (d == '}' || d == ']') {
          if (--depth == 0) return true;
        }
      }
      error = std::string("unterminated value, expected '") + close + "'";
      return false;
    }
    // A number, true, false or null. Taken as a token and interpreted.
    const std::size_t start = at;
    while (at < text.size() && text[at] != ',' && text[at] != '}' &&
           !std::isspace(static_cast<unsigned char>(text[at]))) {
      ++at;
    }
    const std::string token = text.substr(start, at - start);
    if (token.empty()) {
      error = "expected a value at character " + std::to_string(at + 1);
      return false;
    }
    if (token == "true" || token == "false" || token == "null") return true;
    std::istringstream ss(token);
    ss >> number;
    if (ss.fail() || !ss.eof()) {
      error = "'" + token + "' is not a number";
      return false;
    }
    isNumber = true;
    return true;
  }
};

}  // namespace

bool parseSiteChoice(std::istream &in, SiteChoice &choice, std::string &error) {
  choice = SiteChoice{};
  error.clear();

  std::ostringstream all;
  all << in.rdbuf();
  const std::string text = all.str();

  Reader r(text);
  r.skipSpace();
  if (r.done()) {
    // An empty file is a valid statement: decide for me.
    choice.loaded = true;
    return true;
  }

  if (!r.expect('{')) {
    error = r.error;
    return false;
  }

  r.skipSpace();
  if (r.peek() == '}') {
    ++r.at;
    choice.loaded = true;
    return true;
  }

  for (;;) {
    std::string key;
    if (!r.readString(key)) {
      error = r.error;
      return false;
    }
    if (!r.expect(':')) {
      error = r.error;
      return false;
    }

    std::string valueText;
    double number = 0.0;
    bool isString = false, isNumber = false;
    if (!r.readValue(valueText, number, isString, isNumber)) {
      error = r.error;
      return false;
    }

    // Unknown keys are ignored on purpose. A file that refuses to load because
    // it carries a field this build does not know about is a file that cannot
    // be shared between two versions of the add-on.
    if (key == "site" && isString) {
      choice.site = valueText;
    } else if (key == "runway") {
      if (isNumber) {
        choice.runway = static_cast<int>(number);
      } else if (isString) {
        // "33" and "auto" both allowed, because a user writing a runway number
        // in quotes has not made a mistake worth refusing over.
        if (valueText == "auto" || valueText.empty()) {
          choice.runway = 0;
        } else {
          std::istringstream ss(valueText);
          int designator = 0;
          ss >> designator;
          if (ss.fail()) {
            error = "runway: '" + valueText + "' is neither a number nor \"auto\"";
            return false;
          }
          choice.runway = designator;
        }
      }
    }

    r.skipSpace();
    if (r.peek() == ',') {
      ++r.at;
      r.skipSpace();
      // A trailing comma before the closing brace is accepted. Strict JSON
      // forbids it and every human writes one eventually.
      if (r.peek() == '}') {
        ++r.at;
        break;
      }
      continue;
    }
    if (r.peek() == '}') {
      ++r.at;
      break;
    }
    error = "expected ',' or '}' at character " + std::to_string(r.at + 1);
    return false;
  }

  if (choice.runway != 0 && (choice.runway < 1 || choice.runway > 36)) {
    error = "runway " + std::to_string(choice.runway) +
            " is not a designator; they run from 1 to 36";
    return false;
  }

  choice.loaded = true;
  return true;
}

bool writeSiteChoice(std::ostream &out, const SiteChoice &choice) {
  if (!out) return false;

  // Written with the comments a human needs, because this file is edited by
  // hand as often as it is written by the MFD, and a bare pair of fields with
  // no explanation is exactly the kind of configuration nobody dares change.
  out << "{\n"
      << "  // Where to land. Written by the MFD; edit it by hand if you\n"
      << "  // prefer - the reader takes // and # comments and does not mind\n"
      << "  // a trailing comma.\n"
      << "  //\n"
      << "  // This names a CHOICE and never runway data. Every coordinate,\n"
      << "  // heading, length and elevation still comes from Orbiter's own\n"
      << "  // base configuration, so scenery add-ons keep working and a\n"
      << "  // runway this file has never heard of works the moment Orbiter\n"
      << "  // knows about it.\n"
      << "\n";

  if (choice.site.empty()) {
    out << "  // Empty: the nearest base that actually has a runway.\n"
        << "  \"site\": \"\",\n";
  } else {
    out << "  // Matched as a substring of the name Orbiter gives the base.\n"
        << "  \"site\": \"";
    for (char c : choice.site) {
      if (c == '"' || c == '\\') out << '\\';
      out << c;
    }
    out << "\",\n";
  }

  out << "\n";
  if (choice.runway == 0) {
    out << "  // The autopilot chooses: the longest strip, then which end and\n"
        << "  // which side of the alignment cone from the energy it has.\n"
        << "  \"runway\": \"auto\"\n";
  } else {
    out << "  // The designator names the END to land on. 33 and 15 are the\n"
        << "  // two ends of one strip and they face opposite ways.\n"
        << "  \"runway\": " << choice.runway << "\n";
  }
  out << "}\n";
  return static_cast<bool>(out);
}

}  // namespace nav
}  // namespace deorb
