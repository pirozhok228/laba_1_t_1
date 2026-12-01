
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>


namespace {

constexpr double EPS = 1e-9;

bool nearlyEqual(double a, double b) { return std::fabs(a - b) <= EPS; }

void requireFinite(double v, const char* what) {
    if (!std::isfinite(v)) {
        throw std::invalid_argument(std::string(what) + ": NaN or infinity is not allowed");
    }
}

}

class Vector2D {
public:
    explicit Vector2D(double dx = 0.0, double dy = 0.0) : dx_(dx), dy_(dy) {
        requireFinite(dx, "Vector2D");
        requireFinite(dy, "Vector2D");
    }

    double dx() const { return dx_; }
    double dy() const { return dy_; }
    double length() const { return std::hypot(dx_, dy_); }
    double dot(const Vector2D& o) const { return dx_ * o.dx_ + dy_ * o.dy_; }

    Vector2D operator-() const { return Vector2D(-dx_, -dy_); }
    Vector2D operator+(const Vector2D& o) const { return Vector2D(dx_ + o.dx_, dy_ + o.dy_); }
    Vector2D operator-(const Vector2D& o) const { return Vector2D(dx_ - o.dx_, dy_ - o.dy_); }
    Vector2D operator*(double k) const { return Vector2D(dx_ * k, dy_ * k); }
    Vector2D operator/(double k) const {
        if (k == 0.0) throw std::domain_error("Vector2D: division by zero");
        return Vector2D(dx_ / k, dy_ / k);
    }

    bool operator==(const Vector2D& o) const {
        return nearlyEqual(dx_, o.dx_) && nearlyEqual(dy_, o.dy_);
    }
    bool operator!=(const Vector2D& o) const { return !(*this == o); }

private:
    double dx_;
    double dy_;
};

Vector2D operator*(double k, const Vector2D& v) { return v * k; }

std::ostream& operator<<(std::ostream& os, const Vector2D& v) {
    return os << '<' << v.dx() << ", " << v.dy() << '>';
}

class Point2D {
public:
    explicit Point2D(double x = 0.0, double y = 0.0) : x_(x), y_(y) {
        requireFinite(x, "Point2D");
        requireFinite(y, "Point2D");
    }

    double x() const { return x_; }
    double y() const { return y_; }

    Point2D operator+(const Vector2D& v) const { return Point2D(x_ + v.dx(), y_ + v.dy()); }
    Point2D operator-(const Vector2D& v) const { return Point2D(x_ - v.dx(), y_ - v.dy()); }
    Vector2D operator-(const Point2D& o) const { return Vector2D(x_ - o.x_, y_ - o.y_); }

    bool operator==(const Point2D& o) const { return nearlyEqual(x_, o.x_) && nearlyEqual(y_, o.y_); }
    bool operator!=(const Point2D& o) const { return !(*this == o); }

private:
    double x_;
    double y_;
};

std::ostream& operator<<(std::ostream& os, const Point2D& p) {
    return os << '(' << p.x() << ", " << p.y() << ')';
}

class Intersection;

class Rect2D {
public:
    Rect2D(const Point2D& min, const Point2D& max) : min_(min), max_(max) {
        if (min.x() > max.x() || min.y() > max.y()) {
            throw std::invalid_argument("Rect2D: min must not exceed max on either axis");
        }
    }

    const Point2D& min() const { return min_; }
    const Point2D& max() const { return max_; }
    double width() const { return max_.x() - min_.x(); }
    double height() const { return max_.y() - min_.y(); }

    bool contains(const Point2D& p) const {
        return p.x() >= min_.x() - EPS && p.x() <= max_.x() + EPS &&
               p.y() >= min_.y() - EPS && p.y() <= max_.y() + EPS;
    }

    Intersection operator&(const Rect2D& o) const;

    Rect2D operator|(const Rect2D& o) const {
        return Rect2D(Point2D(std::min(min_.x(), o.min_.x()), std::min(min_.y(), o.min_.y())),
                      Point2D(std::max(max_.x(), o.max_.x()), std::max(max_.y(), o.max_.y())));
    }

    Rect2D translated(const Vector2D& v) const { return Rect2D(min_ + v, max_ + v); }

    Rect2D inflated(double margin) const {
        if (margin < 0.0) throw std::invalid_argument("Rect2D: margin cannot be negative");
        const Vector2D m(margin, margin);
        return Rect2D(min_ - m, max_ + m);
    }

    bool operator==(const Rect2D& o) const { return min_ == o.min_ && max_ == o.max_; }
    bool operator!=(const Rect2D& o) const { return !(*this == o); }

private:
    Point2D min_;
    Point2D max_;
};

std::ostream& operator<<(std::ostream& os, const Rect2D& r) {
    return os << '[' << r.min() << " - " << r.max() << ']';
}

class Intersection {
public:
    Intersection() : exists_(false), area_(Point2D(), Point2D()) {}
    explicit Intersection(const Rect2D& area) : exists_(true), area_(area) {}

    bool exists() const { return exists_; }
    explicit operator bool() const { return exists_; }

    const Rect2D& area() const {
        if (!exists_) throw std::logic_error("Intersection: no common area");
        return area_;
    }

private:
    bool exists_;
    Rect2D area_;
};

inline Intersection Rect2D::operator&(const Rect2D& o) const {
    const double lx = std::max(min_.x(), o.min_.x());
    const double ly = std::max(min_.y(), o.min_.y());
    const double hx = std::min(max_.x(), o.max_.x());
    const double hy = std::min(max_.y(), o.max_.y());
    if (lx > hx + EPS || ly > hy + EPS) return Intersection();
    return Intersection(Rect2D(Point2D(lx, ly), Point2D(std::max(lx, hx), std::max(ly, hy))));
}

class Shape {
public:
    virtual ~Shape() = default;

    virtual Rect2D boundingBox() const = 0;
    virtual void move(const Vector2D& v) = 0;
    virtual bool contains(const Point2D& p) const = 0;
    virtual std::string toString() const = 0;

    virtual char symbol() const = 0;
    virtual char symbolAt(const Point2D&) const { return symbol(); }

    virtual bool isOrHolds(const Shape* other) const { return other == this; }

protected:
    Shape() = default;
    Shape(const Shape&) = delete;
    Shape& operator=(const Shape&) = delete;
};

class Circle : public Shape {
public:
    Circle(const Point2D& center, double radius) : center_(center), radius_(radius) {
        requireFinite(radius, "Circle");
        if (radius <= 0.0) throw std::invalid_argument("Circle: radius must be positive");
    }

    Rect2D boundingBox() const override {
        const Vector2D r(radius_, radius_);
        return Rect2D(center_ - r, center_ + r);
    }
    void move(const Vector2D& v) override { center_ = center_ + v; }
    bool contains(const Point2D& p) const override {
        return (p - center_).length() <= radius_ + EPS;
    }
    std::string toString() const override {
        std::ostringstream os;
        os << "Circle(center=" << center_ << ", r=" << radius_ << ')';
        return os.str();
    }
    char symbol() const override { return 'O'; }

private:
    Point2D center_;
    double radius_;
};

class Rectangle : public Shape {
public:
    explicit Rectangle(const Rect2D& area) : area_(area) {}

    Rect2D boundingBox() const override { return area_; }
    void move(const Vector2D& v) override { area_ = area_.translated(v); }
    bool contains(const Point2D& p) const override { return area_.contains(p); }
    std::string toString() const override {
        std::ostringstream os;
        os << "Rectangle" << area_;
        return os.str();
    }
    char symbol() const override { return 'R'; }

private:
    Rect2D area_;
};

class Segment : public Shape {
public:
    Segment(const Point2D& a, const Point2D& b, double tolerance = 0.5)
        : a_(a), b_(b), tolerance_(tolerance) {
        requireFinite(tolerance, "Segment");
        if (tolerance < 0.0) throw std::invalid_argument("Segment: tolerance cannot be negative");
    }

    Rect2D boundingBox() const override {
        const Rect2D ends(Point2D(std::min(a_.x(), b_.x()), std::min(a_.y(), b_.y())),
                          Point2D(std::max(a_.x(), b_.x()), std::max(a_.y(), b_.y())));
        return ends.inflated(tolerance_);
    }
    void move(const Vector2D& v) override {
        a_ = a_ + v;
        b_ = b_ + v;
    }
    bool contains(const Point2D& p) const override {
        return distanceTo(p) <= tolerance_ + EPS;
    }
    std::string toString() const override {
        std::ostringstream os;
        os << "Segment(" << a_ << " -> " << b_ << ", tol=" << tolerance_ << ')';
        return os.str();
    }
    char symbol() const override { return '*'; }

private:
    double distanceTo(const Point2D& p) const {
        const Vector2D ab = b_ - a_;
        const Vector2D ap = p - a_;
        const double len2 = ab.dot(ab);
        if (len2 == 0.0) return ap.length();
        const double t = std::max(0.0, std::min(1.0, ap.dot(ab) / len2));
        return (p - (a_ + ab * t)).length();
    }

    Point2D a_;
    Point2D b_;
    double tolerance_;
};

class Group : public Shape {
public:
    explicit Group(std::vector<std::unique_ptr<Shape>> children) {
        if (children.empty()) throw std::invalid_argument("Group: group cannot be empty");
        for (const auto& c : children) {
            if (!c) throw std::invalid_argument("Group: null child");
        }
        children_ = std::move(children);
    }

    Shape* add(std::unique_ptr<Shape>&& child) {
        if (!child) throw std::invalid_argument("Group: null child");
        if (child->isOrHolds(this)) {
            throw std::invalid_argument("Group: a group cannot contain itself");
        }
        children_.push_back(std::move(child));
        return children_.back().get();
    }

    std::size_t size() const { return children_.size(); }

    Rect2D boundingBox() const override {
        Rect2D box = children_.front()->boundingBox();
        for (std::size_t i = 1; i < children_.size(); ++i) {
            box = box | children_[i]->boundingBox();
        }
        return box;
    }
    void move(const Vector2D& v) override {
        for (auto& c : children_) c->move(v);
    }
    bool contains(const Point2D& p) const override {
        return std::any_of(children_.begin(), children_.end(),
                           [&](const auto& c) { return c->contains(p); });
    }
    std::string toString() const override {
        std::string s = "Group{";
        for (std::size_t i = 0; i < children_.size(); ++i) {
            if (i != 0) s += ", ";
            s += children_[i]->toString();
        }
        return s + "}";
    }
    char symbol() const override { return 'G'; }
    char symbolAt(const Point2D& p) const override {
        for (auto it = children_.rbegin(); it != children_.rend(); ++it) {
            if ((*it)->contains(p)) return (*it)->symbolAt(p);
        }
        return symbol();
    }
    bool isOrHolds(const Shape* other) const override {
        if (other == this) return true;
        return std::any_of(children_.begin(), children_.end(),
                           [&](const auto& c) { return c->isOrHolds(other); });
    }

private:
    std::vector<std::unique_ptr<Shape>> children_;
};

class Editor {
public:
    Shape* add(std::unique_ptr<Shape> shape) {
        if (!shape) throw std::invalid_argument("Editor: null shape");
        shapes_.push_back(std::move(shape));
        return shapes_.back().get();
    }

    bool remove(const Shape* shape) {
        const auto it = find(shape);
        if (it == shapes_.end()) return false;
        shapes_.erase(it);
        return true;
    }

    void moveShape(const Shape* shape, const Vector2D& v) {
        const auto it = find(shape);
        if (it == shapes_.end()) throw std::invalid_argument("Editor: shape does not belong to this editor");
        (*it)->move(v);
    }

    std::size_t size() const { return shapes_.size(); }

    Shape* topAt(const Point2D& p) const {
        for (auto it = shapes_.rbegin(); it != shapes_.rend(); ++it) {
            if ((*it)->contains(p)) return it->get();
        }
        return nullptr;
    }

    std::vector<Shape*> findIn(const Rect2D& area) const {
        std::vector<Shape*> result;
        for (const auto& s : shapes_) {
            if ((s->boundingBox() & area).exists()) result.push_back(s.get());
        }
        return result;
    }

    std::size_t moveIn(const Rect2D& area, const Vector2D& v) {
        const auto hits = findIn(area);
        for (Shape* s : hits) s->move(v);
        return hits.size();
    }

    std::string render(int width, int height) const {
        if (width <= 0 || height <= 0) throw std::invalid_argument("Editor: canvas size must be positive");
        std::string out;
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                const Point2D p(x, y);
                const Shape* top = topAt(p);
                out += top ? top->symbolAt(p) : ' ';
            }
            out += '\n';
        }
        return out;
    }

    std::string describe() const {
        std::string s;
        for (std::size_t i = 0; i < shapes_.size(); ++i) {
            s += std::to_string(i) + ": " + shapes_[i]->toString() + "\n";
        }
        return s;
    }

private:
    using Storage = std::vector<std::unique_ptr<Shape>>;

    Storage::const_iterator find(const Shape* shape) const {
        return std::find_if(shapes_.begin(), shapes_.end(),
                            [&](const auto& s) { return s.get() == shape; });
    }

    Storage shapes_;
};

namespace {

int g_total = 0;
int g_failed = 0;

void check(bool condition, const std::string& name) {
    ++g_total;
    if (!condition) {
        ++g_failed;
        std::cout << "  [FAIL] " << name << '\n';
    } else {
        std::cout << "  [ OK ] " << name << '\n';
    }
}

template <typename Exc, typename F>
bool throwsException(F&& f) {
    try {
        f();
    } catch (const Exc&) {
        return true;
    } catch (...) {
        return false;
    }
    return false;
}

Point2D P(double x, double y) { return Point2D(x, y); }
Vector2D V(double x, double y) { return Vector2D(x, y); }
Rect2D R(double x1, double y1, double x2, double y2) { return Rect2D(P(x1, y1), P(x2, y2)); }

std::unique_ptr<Group> makeSampleGroup() {
    std::vector<std::unique_ptr<Shape>> items;
    items.push_back(std::make_unique<Circle>(P(2, 2), 1));
    items.push_back(std::make_unique<Rectangle>(R(5, 5, 7, 6)));
    return std::make_unique<Group>(std::move(items));
}

void testGeometry() {
    std::cout << "Vector2D / Point2D tests\n";
    const Point2D p = P(1, 2);
    const Vector2D v = V(3, 4);

    check(p + v == P(4, 6), "Point + Vector");
    check(P(4, 6) - p == V(3, 4), "Point - Point -> Vector");
    check(P(4, 6) - v == p, "Point - Vector");
    check(V(1, 2) + V(3, 4) == V(4, 6), "Vector + Vector");
    check(V(3, 4) - V(1, 2) == V(2, 2), "Vector - Vector");
    check(v * 2 == V(6, 8), "Vector * scalar");
    check(2 * v == V(6, 8), "scalar * Vector");
    check(v / 2 == V(1.5, 2), "Vector / scalar");
    check(-v == V(-3, -4), "unary minus");
    check(nearlyEqual(v.length(), 5.0), "vector length");
    check(nearlyEqual(V(1, 2).dot(V(3, 4)), 11.0), "dot product");
    check(throwsException<std::domain_error>([&] { (void)(v / 0.0); }),
          "division by zero -> domain_error");

    check(p == P(1, 2) && !(p != P(1, 2)), "== for equal points");
    check(p != P(1, 3) && !(p == P(1, 3)), "!= for different points");
    check(v == V(3, 4) && v != V(3, 5), "== / != for vectors");
    check(p == P(1, 2) && v == V(3, 4), "operations do not modify operands (immutability)");
    check(throwsException<std::invalid_argument>([] { (void)P(NAN, 0); }), "NaN in Point2D -> exception");
    check(throwsException<std::invalid_argument>([] { (void)V(0, INFINITY); }), "inf in Vector2D -> exception");
}

void testRect() {
    std::cout << "Rect2D tests\n";
    const Rect2D r = R(0, 0, 4, 3);
    check(nearlyEqual(r.width(), 4) && nearlyEqual(r.height(), 3), "width and height");
    check(r.contains(P(2, 1)), "point inside");
    check(r.contains(P(0, 0)) && r.contains(P(4, 3)), "corner points belong to the rectangle");
    check(!r.contains(P(5, 1)) && !r.contains(P(2, -0.1)), "points outside");
    check(throwsException<std::invalid_argument>([] { (void)R(5, 0, 0, 3); }), "min > max -> exception");

    const Rect2D a = R(0, 0, 4, 4), b = R(2, 2, 6, 6);
    const Intersection i = a & b;
    check(i.exists() && i.area() == R(2, 2, 4, 4), "intersection with common area");
    check((a & b).exists() && (b & a).exists() && (a & b).area() == (b & a).area(),
          "intersection is commutative");
    const Intersection touch = R(0, 0, 2, 2) & R(2, 0, 4, 2);
    check(touch.exists() && nearlyEqual(touch.area().width(), 0), "touching boundaries -> degenerate area");
    const Intersection none = R(0, 0, 1, 1) & R(2, 2, 3, 3);
    check(!none.exists() && !static_cast<bool>(none), "non-intersecting rectangles -> no common area");
    check(throwsException<std::logic_error>([&] { (void)none.area(); }),
          "area() without intersection -> exception");
    const Intersection inside = R(0, 0, 10, 10) & R(2, 2, 3, 3);
    check(inside.exists() && inside.area() == R(2, 2, 3, 3), "nested rectangle");
    check((a | b) == R(0, 0, 6, 6), "union");
    check(r.translated(V(1, 1)) == R(1, 1, 5, 4) && r == R(0, 0, 4, 3), "translated does not modify the original");
    check(r.inflated(1) == R(-1, -1, 5, 4), "inflated");
    check(throwsException<std::invalid_argument>([&] { (void)r.inflated(-1); }), "negative margin -> exception");
    check(r == R(0, 0, 4, 3) && r != R(0, 0, 4, 4), "== / != for Rect2D");
}

void testCircle() {
    std::cout << "Circle tests\n";
    Circle c(P(5, 5), 2);
    check(c.contains(P(5, 5)), "center belongs to the circle");
    check(c.contains(P(7, 5)), "point on the boundary belongs to the circle");
    check(c.contains(P(6, 6)), "point inside belongs to the circle");
    check(!c.contains(P(8, 5)) && !c.contains(P(7, 7)), "points outside do not belong to the circle");
    check(c.boundingBox() == R(3, 3, 7, 7), "bounding box");
    c.move(V(1, -1));
    check(c.boundingBox() == R(4, 2, 8, 6), "moving changes the center, radius remains unchanged");
    check(c.contains(P(6, 4)) && c.contains(P(8, 4)), "after moving");
    check(c.symbol() == 'O' && !c.toString().empty(), "symbol and text");
    check(throwsException<std::invalid_argument>([] { Circle x(P(0, 0), 0); }), "radius 0 -> exception");
    check(throwsException<std::invalid_argument>([] { Circle x(P(0, 0), -1); }), "radius < 0 -> exception");
    check(throwsException<std::invalid_argument>([] { Circle x(P(0, 0), NAN); }), "radius NaN -> exception");
}

void testRectangle() {
    std::cout << "Rectangle tests\n";
    Rectangle r(R(0, 0, 4, 3));
    check(r.contains(P(4, 3)) && r.contains(P(0, 0)) && r.contains(P(2, 1)), "boundary and interior");
    check(!r.contains(P(5, 3)) && !r.contains(P(2, 3.1)), "outside");
    check(r.boundingBox() == R(0, 0, 4, 3), "bounding box");
    r.move(V(1, 1));
    check(r.boundingBox() == R(1, 1, 5, 4), "moving");
    check(r.symbol() == 'R' && !r.toString().empty(), "symbol and text");
}

void testSegment() {
    std::cout << "Segment tests\n";
    Segment s(P(0, 0), P(10, 0), 0.5);
    check(s.contains(P(0, 0)) && s.contains(P(10, 0)) && s.contains(P(5, 0)), "endpoints and midpoint");
    check(s.contains(P(5, 0.4)) && !s.contains(P(5, 0.6)), "perpendicular tolerance");
    check(s.contains(P(10.4, 0)) && !s.contains(P(11, 0)), "beyond endpoint - distance to endpoint");
    check(s.boundingBox() == R(-0.5, -0.5, 10.5, 0.5), "bounding box includes tolerance");

    Segment d(P(0, 0), P(10, 10), 0.1);
    check(d.contains(P(5, 5)) && d.contains(P(5, 5.05)) && !d.contains(P(5, 5.5)), "diagonal segment");

    Segment dot(P(3, 3), P(3, 3), 0.5);
    check(dot.contains(P(3, 3.4)) && !dot.contains(P(3, 4)), "degenerate segment (point)");

    s.move(V(0, 5));
    check(s.contains(P(5, 5)) && !s.contains(P(5, 0)), "moving");
    check(s.symbol() == '*' && !s.toString().empty(), "symbol and text");
    check(throwsException<std::invalid_argument>([] { Segment x(P(0, 0), P(1, 1), -1); }),
          "negative tolerance -> exception");
}

void testGroup() {
    std::cout << "Group tests\n";
    auto gp = makeSampleGroup();
    Group& g = *gp;
    check(g.size() == 2, "group size");
    check(g.boundingBox() == R(1, 1, 7, 6), "bounding box of all objects");
    check(g.contains(P(2, 2)) && g.contains(P(6, 5.5)) && !g.contains(P(4, 4)),
          "belongs if at least one child contains the point");
    g.move(V(10, 0));
    check(g.contains(P(12, 2)) && !g.contains(P(2, 2)), "moving moves all children");
    check(g.boundingBox() == R(11, 1, 17, 6), "bounding box after moving");
    const std::string text = g.toString();
    check(text.find("Circle") != std::string::npos && text.find("Rectangle") != std::string::npos,
          "text includes nested objects");

    check(throwsException<std::invalid_argument>([] { Group x(std::vector<std::unique_ptr<Shape>>{}); }),
          "empty group -> exception");
    check(throwsException<std::invalid_argument>([] {
              std::vector<std::unique_ptr<Shape>> v;
              v.push_back(nullptr);
              Group x(std::move(v));
          }),
          "null child -> exception");
    check(throwsException<std::invalid_argument>([&] { g.add(nullptr); }), "add(nullptr) -> exception");
    g.add(std::make_unique<Segment>(P(0, 0), P(1, 1)));
    check(g.size() == 3, "add increases size");

    std::vector<std::unique_ptr<Shape>> items;
    items.push_back(makeSampleGroup());
    Group outer(std::move(items));
    check(outer.boundingBox() == R(1, 1, 7, 6) && outer.contains(P(2, 2)), "nested group");
    outer.move(V(1, 1));
    check(outer.contains(P(3, 3)) && !outer.contains(P(2, 2)), "moving a nested group");
    check(outer.toString().find("Group{Group{") == 0, "nested group text");

    std::vector<std::unique_ptr<Shape>> layers;
    layers.push_back(std::make_unique<Rectangle>(R(0, 0, 4, 4)));
    layers.push_back(std::make_unique<Circle>(P(2, 2), 1));
    Group lg(std::move(layers));
    check(lg.symbolAt(P(2, 2)) == 'O' && lg.symbolAt(P(0, 0)) == 'R', "inside a group, the last object is on top");

    std::unique_ptr<Shape> top = makeSampleGroup();
    auto* topGroup = static_cast<Group*>(top.get());
    auto* inner = static_cast<Group*>(topGroup->add(makeSampleGroup()));
    check(throwsException<std::invalid_argument>([&] { inner->add(std::move(top)); }),
          "indirect cycle (ancestor inside child) -> exception");
    check(top != nullptr, "ownership remains with the caller after rejection");
    check(throwsException<std::invalid_argument>([&] { topGroup->add(std::move(top)); }),
          "direct cycle (group inside itself) -> exception");
}

void testEditor() {
    std::cout << "Editor tests\n";
    Editor empty;
    check(empty.size() == 0 && empty.topAt(P(0, 0)) == nullptr, "empty editor");
    check(empty.findIn(R(0, 0, 10, 10)).empty() && empty.moveIn(R(0, 0, 10, 10), V(1, 1)) == 0,
          "empty editor: findIn / moveIn");
    check(empty.render(2, 1) == "  \n", "empty editor: render");
    check(throwsException<std::invalid_argument>([&] { empty.add(nullptr); }), "add(nullptr) -> exception");
    check(throwsException<std::invalid_argument>([&] { (void)empty.render(0, 5); }),
          "zero-sized canvas -> exception");

    Editor e;
    Shape* rect = e.add(std::make_unique<Rectangle>(R(0, 0, 10, 10)));
    Shape* circ = e.add(std::make_unique<Circle>(P(5, 5), 2));
    check(e.topAt(P(5, 5)) == circ, "top object is selected at the intersection (added later)");
    check(e.topAt(P(0, 0)) == rect, "bottom object is selected outside the top object");
    check(e.topAt(P(20, 20)) == nullptr, "point outside all objects");

    Circle foreign(P(0, 0), 1);
    check(!e.remove(&foreign), "removing a foreign object -> false");
    check(throwsException<std::invalid_argument>([&] { e.moveShape(&foreign, V(1, 1)); }),
          "moving a foreign object -> exception");
    check(e.remove(circ) && e.size() == 1, "removing an object");
    check(e.topAt(P(5, 5)) == rect, "bottom object becomes visible after removal");
    check(!e.remove(circ), "repeated removal -> false");
    e.moveShape(rect, V(100, 0));
    check(e.topAt(P(0, 0)) == nullptr && e.topAt(P(105, 5)) == rect, "moving an object");

    Editor f;
    Shape* a = f.add(std::make_unique<Rectangle>(R(0, 0, 2, 2)));
    Shape* b = f.add(std::make_unique<Circle>(P(10, 10), 1));
    Shape* c = f.add(std::make_unique<Rectangle>(R(2, 0, 4, 2)));
    const auto hits = f.findIn(R(1, 1, 2.5, 2.5));
    check(hits.size() == 2 && hits[0] == a && hits[1] == c, "findIn: intersecting objects, in drawing order");
    check(f.findIn(R(50, 50, 60, 60)).empty(), "findIn: empty result");
    check(f.findIn(R(4, 0, 5, 2)).size() == 1, "findIn: touching boundaries count as intersection");
    check(f.moveIn(R(1, 1, 2.5, 2.5), V(5, 0)) == 2, "moveIn: number of moved objects");
    check(a->boundingBox() == R(5, 0, 7, 2) && c->boundingBox() == R(7, 0, 9, 2),
          "moveIn: each object is moved exactly once");
    check(b->boundingBox() == R(9, 9, 11, 11), "moveIn: other objects remain unchanged");
    check(f.moveIn(R(50, 50, 60, 60), V(1, 1)) == 0, "moveIn: empty area");

    Editor g;
    g.add(std::make_unique<Rectangle>(R(0, 0, 2, 1)));
    check(g.render(4, 3) == "RRR \nRRR \n    \n", "render: one rectangle");
    g.add(std::make_unique<Circle>(P(1, 0), 1));
    check(g.render(4, 3) == "OOO \nROR \n    \n", "render: overlapping objects (circle on top)");

    Editor h;
    std::vector<std::unique_ptr<Shape>> items;
    items.push_back(std::make_unique<Rectangle>(R(0, 0, 2, 1)));
    items.push_back(std::make_unique<Circle>(P(1, 0), 1));
    h.add(std::make_unique<Group>(std::move(items)));
    check(h.render(4, 3) == "OOO \nROR \n    \n", "render: group produces the same result");
    check(!h.describe().empty(), "describe");
}

}

void demo() {
    std::cout << "\nDemonstration\n";
    Editor editor;
    editor.add(std::make_unique<Rectangle>(R(2, 3, 14, 8)));
    editor.add(std::make_unique<Circle>(P(10, 4), 3));
    editor.add(std::make_unique<Segment>(P(0, 0), P(24, 10), 0.4));

    std::cout << editor.describe() << '\n' << editor.render(26, 12) << '\n';

    const Shape* top = editor.topAt(P(10, 4));
    std::cout << "Top object at point (10, 4): " << (top ? top->toString() : "none") << '\n';

    const auto found = editor.findIn(R(0, 0, 3, 3));
    std::cout << "Objects in area [(0,0)-(3,3)]: " << found.size() << '\n';

    editor.moveIn(R(0, 0, 3, 3), V(0, 2));
    std::cout << "\nAfter moving objects in the area by (0, 2):\n" << editor.render(26, 12);
}

int main() {
    testGeometry();
    testRect();
    testCircle();
    testRectangle();
    testSegment();
    testGroup();
    testEditor();

    std::cout << "\nTotal checks: " << g_total << ", failed: " << g_failed << '\n';
    if (g_failed != 0) return 1;

    demo();
    return 0;
}
