// The user's landing site choice, and the file it is written in.
//
// The parser is small and hand written, because release principle 1 is zero
// external dependencies and a library for reading two fields would be an absurd
// price to pay for the risk of a version mismatch stopping the module loading.
// Small and hand written is exactly the kind of thing that needs tests.

#include <sstream>
#include <string>

#include "TestFramework.h"
#include "deorb/core/nav/SiteChoice.h"

using namespace deorb;
using namespace deorb::nav;

namespace {

bool parse(const std::string &text, SiteChoice &choice, std::string &error) {
  std::istringstream in(text);
  return parseSiteChoice(in, choice, error);
}

}  // namespace

TEST(TheShippedExampleParses) {
  // The example is what a user starts from, so it must survive its own comments.
  const std::string example = R"({
  // Where to land.
  "site": "Cape Canaveral",

  # Two comment styles, because both get used.
  "runway": "auto"
})";
  SiteChoice choice;
  std::string error;
  CHECK(parse(example, choice, error));
  CHECK(error.empty());
  CHECK(choice.loaded);
  CHECK(choice.site == "Cape Canaveral");
  CHECK(choice.runway == 0);
}

TEST(ADesignatorNamesAnEnd) {
  SiteChoice choice;
  std::string error;
  CHECK(parse(R"({"site":"Canaveral","runway":33})", choice, error));
  CHECK(error.empty());
  CHECK(choice.site == "Canaveral");
  CHECK(choice.runway == 33);
}

// A number in quotes is not a mistake worth refusing over, and neither is a
// trailing comma. Both are things every human writes eventually.
TEST(TheParserForgivesWhatIsNotAmbiguous) {
  SiteChoice a, b;
  std::string error;
  CHECK(parse(R"({"runway":"13"})", a, error));
  CHECK(a.runway == 13);
  CHECK(parse(R"({"site":"Habana","runway":9,})", b, error));
  CHECK(b.runway == 9);
  CHECK(b.site == "Habana");
}

// Absent fields are a defined statement - decide for me - and not an error.
TEST(AnEmptyChoiceMeansTheAutopilotDecides) {
  SiteChoice empty, braces;
  std::string error;
  CHECK(parse("", empty, error));
  CHECK(empty.loaded);
  CHECK(empty.site.empty());
  CHECK(empty.runway == 0);

  CHECK(parse("{}", braces, error));
  CHECK(braces.loaded);
  CHECK(braces.runway == 0);
}

// A key this build does not know about must not stop the file loading, or a
// choice written by a later version cannot be read by an earlier one.
TEST(UnknownKeysAreIgnoredRatherThanRefused) {
  SiteChoice choice;
  std::string error;
  CHECK(parse(R"({"site":"Canaveral","approach":{"side":"left"},"tags":[1,2],"runway":15})",
              choice, error));
  CHECK(error.empty());
  CHECK(choice.site == "Canaveral");
  CHECK(choice.runway == 15);
}

// But a file that is malformed, or that states something impossible, is
// reported. A user who wrote a choice down is entitled to know it was not
// understood rather than to discover it by landing somewhere else.
TEST(AMalformedChoiceIsReportedAndNotGuessedAt) {
  SiteChoice choice;
  std::string error;

  CHECK(!parse(R"({"site":"Canaveral")", choice, error));
  CHECK(!error.empty());

  error.clear();
  CHECK(!parse(R"({"runway":41})", choice, error));
  CHECK(!error.empty());

  error.clear();
  CHECK(!parse(R"({"runway":"north"})", choice, error));
  CHECK(!error.empty());

  error.clear();
  CHECK(!parse(R"({"site":"unterminated)", choice, error));
  CHECK(!error.empty());
}

// A brace inside a string must not be taken for the end of an object, and a
// nested object must not end the outer one early. Both are the classic ways a
// hand written reader goes wrong.
TEST(BracesInsideStringsAndNestingDoNotConfuseTheReader) {
  SiteChoice choice;
  std::string error;
  CHECK(parse(R"({"site":"a } base { name","runway":21})", choice, error));
  CHECK(error.empty());
  CHECK(choice.site == "a } base { name");
  CHECK(choice.runway == 21);

  CHECK(parse(R"({"nested":{"a":{"b":1}},"runway":27})", choice, error));
  CHECK(error.empty());
  CHECK(choice.runway == 27);
}

// What the MFD writes, the reader must read back. A choice made with a button
// and lost at the next session is not a setting, it is a gesture.
TEST(AWrittenChoiceReadsBackAsItself) {
  const SiteChoice cases[] = {
      SiteChoice{"Cape Canaveral", 33, true},
      SiteChoice{"Cape Canaveral", 0, true},
      SiteChoice{"", 0, true},
      SiteChoice{"Habana", 9, true},
      // A name with the characters that would break a naive writer.
      SiteChoice{"a \"quoted\" name", 27, true},
  };

  for (const SiteChoice &wanted : cases) {
    std::ostringstream out;
    CHECK(writeSiteChoice(out, wanted));

    SiteChoice back;
    std::string error;
    std::istringstream in(out.str());
    CHECK(parseSiteChoice(in, back, error));
    CHECK(error.empty());
    CHECK(back.site == wanted.site);
    CHECK(back.runway == wanted.runway);
  }
}
