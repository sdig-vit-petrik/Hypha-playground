#include "slung_load/registry.h"

#include <gtest/gtest.h>

namespace {

struct Shape
{
  virtual ~Shape() = default;
  virtual double area() const = 0;
};
struct Square : Shape
{
  explicit Square(double side) : side(side) {}
  double area() const override
  {
    return side * side;
  }
  double side;
};

using slung_load::Registry;

Registry<Shape, double> shapes()
{
  Registry<Shape, double> all("shape");
  all.add("square", [](double side) { return std::make_unique<Square>(side); });
  all.add("double_square", [](double side) { return std::make_unique<Square>(2 * side); });
  return all;
}

TEST(Registry, MakesTheOneAskedForFromWhatItIsGiven)
{
  EXPECT_EQ(shapes().make("square", 3.0)->area(), 9.0);
  EXPECT_EQ(shapes().make("double_square", 3.0)->area(), 36.0);
}

TEST(Registry, ANameThatNobodyHasSaysWhatThereIs)
{
  try {
    shapes().make("circle", 1.0);
    FAIL();
  } catch (const std::invalid_argument& error) {
    EXPECT_STREQ(error.what(), "no shape is called 'circle'; there are: double_square, square");
  }
}

TEST(Registry, TwoOfOneNameAreRefused)
{
  auto all = shapes();
  EXPECT_THROW(all.add("square", [](double side) { return std::make_unique<Square>(side); }), std::logic_error);
}

}  // namespace
