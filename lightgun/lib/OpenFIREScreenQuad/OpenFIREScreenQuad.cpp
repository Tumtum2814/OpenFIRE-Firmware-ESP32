/*!
 * @file OpenFIREScreenQuad.cpp
 * @brief Finds the corners of a lit screen in an 8 bit grayscale frame.
 *
 * @copyright GNU Lesser General Public License
 */

#include "OpenFIREScreenQuad.h"

#include <math.h>
#include <new>
#include <stdlib.h>

namespace {
// Gray levels between the dark surroundings and the lit outline, below which there is no screen.
constexpr int MIN_CONTRAST = 40;
// Position of the threshold between dark and bright: below the middle, to keep a thin border whole.
constexpr float THRESHOLD_POSITION = 0.42f;
// Smallest region taken as a screen, in pixels.
constexpr int MIN_WIDTH = 24;
constexpr int MIN_HEIGHT = 16;
// Distance from the side of the frame at which an outline counts as cut by it, in pixels.
constexpr int CLIP_MARGIN = 2;
// Reach of the search across an edge for its sub-pixel position, in pixels.
constexpr float SEARCH_OUT = 4.0f;
constexpr float SEARCH_IN = 4.0f;
constexpr float SEARCH_STEP = 0.5f;
constexpr int SEARCH_COUNT = (int)((SEARCH_OUT + SEARCH_IN) / SEARCH_STEP) + 1;
constexpr int EDGE_SAMPLES = 48;
// Largest typical distance of the outline from a straight edge, in pixels. Leaves room for lens curvature.
constexpr float MAX_EDGE_RMS = 1.2f;

inline float minimum(float a, float b) { return a < b ? a : b; }
inline float maximum(float a, float b) { return a > b ? a : b; }
}

bool OpenFIREScreenQuad::begin(int width, int height) {
    end();
    if (width < MIN_WIDTH * 2 || height < MIN_HEIGHT * 2 || width > 1024 || height > 1024)
        return false;

    w = width;
    h = height;
    runs = new (std::nothrow) Run[MAX_RUNS];
    boxes = new (std::nothrow) int16_t[MAX_RUNS * 4];
    points = new (std::nothrow) Point[4 * height + 4];
    if (runs == nullptr || boxes == nullptr || points == nullptr) {
        end();
        return false;
    }
    return true;
}

void OpenFIREScreenQuad::end() {
    delete[] runs;
    delete[] boxes;
    delete[] points;
    runs = nullptr;
    boxes = nullptr;
    points = nullptr;
    w = h = runCount = 0;
}

int OpenFIREScreenQuad::threshold(const uint8_t* image) const {
    uint32_t histogram[256] = {};
    uint32_t total = 0;
    for (int y = 0; y < h; y += 2) {
        const uint8_t* row = image + y * w;
        for (int x = 0; x < w; x += 2)
            histogram[row[x]]++;
        total += (uint32_t)(w + 1) / 2U;
    }

    // Dark level: the darkest tenth. Bright level: the brightest half per cent, since a white
    // border around a dark picture covers little more than one per cent of the frame.
    int dark = 0;
    for (uint32_t sum = 0; dark < 255; ++dark) {
        sum += histogram[dark];
        if (sum * 10U >= total) break;
    }
    int bright = 255;
    for (uint32_t sum = 0; bright > 0; --bright) {
        sum += histogram[bright];
        if (sum * 200U >= total) break;
    }
    if (bright - dark < MIN_CONTRAST)
        return -1;
    return dark + (int)((bright - dark) * THRESHOLD_POSITION);
}

uint16_t OpenFIREScreenQuad::findRoot(uint16_t run) {
    while (runs[run].parent != run) {
        runs[run].parent = runs[runs[run].parent].parent;
        run = runs[run].parent;
    }
    return run;
}

void OpenFIREScreenQuad::join(uint16_t a, uint16_t b) {
    a = findRoot(a);
    b = findRoot(b);
    if (a < b) runs[b].parent = a;
    else runs[a].parent = b;
}

// Bright pixels of each row as runs, joined to the runs they touch in the row above (also diagonally).
bool OpenFIREScreenQuad::findRuns(const uint8_t* image, int level) {
    runCount = 0;
    int above = 0, aboveEnd = 0;
    for (int y = 0; y < h; ++y) {
        const uint8_t* row = image + y * w;
        const int first = runCount;
        int candidate = above;
        for (int x = 0; x < w;) {
            while (x < w && row[x] < level) ++x;
            if (x == w) break;
            const int x0 = x;
            while (x < w && row[x] >= level) ++x;
            if (runCount == MAX_RUNS)
                return false;   // far too much detail for a dark room with one screen
            const uint16_t current = (uint16_t)runCount++;
            runs[current] = {(int16_t)x0, (int16_t)(x - 1), (int16_t)y, current};

            while (candidate < aboveEnd && runs[candidate].x1 < x0 - 1) ++candidate;
            for (int i = candidate; i < aboveEnd && runs[i].x0 <= x; ++i)
                join(current, (uint16_t)i);
        }
        above = first;
        aboveEnd = runCount;
    }
    return true;
}

// The regions with the largest bounding boxes, largest first.
int OpenFIREScreenQuad::findRegions(Region* regions) {
    for (int i = 0; i < runCount; ++i) {
        const uint16_t root = findRoot((uint16_t)i);
        int16_t* box = boxes + root * 4;
        const Run& run = runs[i];
        // A root is always the first run of its region.
        if (root == i) {
            box[0] = run.x0; box[1] = run.y; box[2] = run.x1; box[3] = run.y;
            continue;
        }
        if (run.x0 < box[0]) box[0] = run.x0;
        if (run.x1 > box[2]) box[2] = run.x1;
        if (run.y > box[3]) box[3] = run.y;
    }

    int count = 0;
    int32_t areas[MAX_REGIONS];
    for (int i = 0; i < runCount; ++i) {
        if (runs[i].parent != i) continue;
        const int16_t* box = boxes + i * 4;
        const int width = box[2] - box[0] + 1, height = box[3] - box[1] + 1;
        if (width < MIN_WIDTH || height < MIN_HEIGHT) continue;
        const int32_t area = (int32_t)width * height;
        int at = count < MAX_REGIONS ? count++ : MAX_REGIONS;
        if (at == MAX_REGIONS) {
            if (area <= areas[MAX_REGIONS - 1]) continue;
            at = MAX_REGIONS - 1;
        }
        for (; at > 0 && areas[at - 1] < area; --at) {
            areas[at] = areas[at - 1];
            regions[at] = regions[at - 1];
        }
        areas[at] = area;
        regions[at] = {box[0], box[1], box[2], box[3], (uint16_t)i};
    }
    return count;
}

// Convex outline of a region: down its right side, then up its left side.
int OpenFIREScreenQuad::hull(const Region& region) {
    const int rows = region.y1 - region.y0 + 1;
    // The second half of the array holds the extremes of each row while the hull is built.
    Point* ends = points + 2 * h + 2;
    for (int i = 0; i < rows; ++i)
        ends[i] = {INT16_MAX, -1};
    for (int i = region.root; i < runCount && runs[i].y <= region.y1; ++i) {
        if (findRoot((uint16_t)i) != region.root) continue;
        Point& row = ends[runs[i].y - region.y0];
        if (runs[i].x0 < row.x) row.x = runs[i].x0;
        if (runs[i].x1 > row.y) row.y = runs[i].x1;
    }

    int count = 0;
    auto add = [&](int start, int16_t x, int16_t y) {
        if (count > 0 && points[count - 1].x == x && points[count - 1].y == y) return;
        while (count - start >= 2) {
            const Point& a = points[count - 2];
            const Point& b = points[count - 1];
            const int32_t turn = (int32_t)(b.x - a.x) * (y - b.y) - (int32_t)(b.y - a.y) * (x - b.x);
            if (turn > 0) break;
            --count;
        }
        points[count++] = {x, y};
    };
    for (int i = 0; i < rows; ++i)
        add(0, ends[i].y, (int16_t)(region.y0 + i));
    const int left = count;
    for (int i = rows - 1; i >= 0; --i)
        add(left, ends[i].x, (int16_t)(region.y0 + i));
    if (count > 1 && points[0].x == points[count - 1].x && points[0].y == points[count - 1].y)
        --count;
    return count;
}

// Reduces the hull to its main corners (Douglas-Peucker on a closed outline).
int OpenFIREScreenQuad::polygon(int hullCount, uint16_t* corners, float& tolerance) const {
    auto farthest = [&](int from) {
        int best = from;
        int32_t bestDistance = -1;
        for (int i = 0; i < hullCount; ++i) {
            const int32_t dx = points[i].x - points[from].x, dy = points[i].y - points[from].y;
            const int32_t distance = dx * dx + dy * dy;
            if (distance > bestDistance) { bestDistance = distance; best = i; }
        }
        return best;
    };
    const int a = farthest(0);
    const int b = farthest(a);
    if (a == b) return 0;

    const float dx = (float)(points[a].x - points[b].x), dy = (float)(points[a].y - points[b].y);
    tolerance = maximum(1.6f, 0.014f * sqrtf(dx * dx + dy * dy));

    int count = 2;
    corners[0] = (uint16_t)(a < b ? a : b);
    corners[1] = (uint16_t)(a < b ? b : a);
    for (int i = 0; i < count;) {
        const int from = corners[i];
        const int to = i + 1 < count ? corners[i + 1] : corners[0] + hullCount;
        const Point& p = points[from];
        const Point& q = points[to % hullCount];
        const float ex = (float)(q.x - p.x), ey = (float)(q.y - p.y);
        const float length = sqrtf(ex * ex + ey * ey);
        float worst = tolerance;
        int split = -1;
        for (int j = from + 1; j < to; ++j) {
            const Point& r = points[j % hullCount];
            const float distance = length > 0.0f ?
                fabsf(ex * (r.y - p.y) - ey * (r.x - p.x)) / length : 0.0f;
            if (distance > worst) { worst = distance; split = j; }
        }
        if (split < 0) { ++i; continue; }
        if (count == MAX_POLYGON) return 0;
        // The indices stay increasing, except that the last side may wrap past the end.
        if (split >= hullCount) {
            for (int j = count; j > 0; --j) corners[j] = corners[j - 1];
            corners[0] = (uint16_t)(split - hullCount);
            ++count;
            i = 0;   // the new first corner starts a new first side
        } else {
            for (int j = count; j > i + 1; --j) corners[j] = corners[j - 1];
            corners[i + 1] = (uint16_t)split;
            ++count;
        }
    }
    return count;
}

// A side along the border of the frame, touching it. The simplified outline can lean away from the
// border by its tolerance, when a corner of the screen is just inside the frame.
bool OpenFIREScreenQuad::clippedEdge(const Point& a, const Point& b, float tolerance) const {
    const int margin = CLIP_MARGIN + (int)ceilf(tolerance);
    auto along = [margin](int da, int db) {
        return (da < CLIP_MARGIN || db < CLIP_MARGIN) && da < margin && db < margin;
    };
    return along(a.x, b.x) || along(a.y, b.y) ||
           along(w - 1 - a.x, w - 1 - b.x) || along(h - 1 - a.y, h - 1 - b.y);
}

float OpenFIREScreenQuad::sample(const uint8_t* image, float x, float y) const {
    if (x < 0.0f || y < 0.0f || x > (float)(w - 1) || y > (float)(h - 1))
        return -1.0f;
    int ix = (int)x, iy = (int)y;
    if (ix > w - 2) ix = w - 2;
    if (iy > h - 2) iy = h - 2;
    const float fx = x - ix, fy = y - iy;
    const uint8_t* p = image + iy * w + ix;
    const float top = p[0] + (p[1] - p[0]) * fx;
    const float bottom = p[w] + (p[w + 1] - p[w]) * fx;
    return top + (bottom - top) * fy;
}

// Fits a line to the points where the frame goes from dark to lit across the edge.
// In: end points and outward normal. Out: the line nx * x + ny * y = c.
bool OpenFIREScreenQuad::refine(const uint8_t* image, Edge& edge) const {
    const float ex = edge.qx - edge.px, ey = edge.qy - edge.py;
    const float length = sqrtf(ex * ex + ey * ey);
    const int wanted = length < EDGE_SAMPLES ? (int)length : EDGE_SAMPLES;
    float xs[EDGE_SAMPLES], ys[EDGE_SAMPLES];
    int found = 0;

    for (int i = 0; i < wanted; ++i) {
        const float along = 0.08f + 0.84f * (i + 0.5f) / wanted;
        const float bx = edge.px + ex * along, by = edge.py + ey * along;
        float level[SEARCH_COUNT];
        float brightest = -1.0f, darkest = 256.0f;
        bool inside = true;
        for (int s = 0; s < SEARCH_COUNT && inside; ++s) {
            const float out = SEARCH_OUT - s * SEARCH_STEP;
            level[s] = sample(image, bx + edge.nx * out, by + edge.ny * out);
            inside = level[s] >= 0.0f;
            brightest = maximum(brightest, level[s]);
            // Only the outer side gives the dark level: the picture may be dark as well.
            if (out >= 0.0f) darkest = minimum(darkest, level[s]);
        }
        if (!inside || brightest - darkest < MIN_CONTRAST * 0.6f) continue;

        const float middle = 0.5f * (brightest + darkest);
        int s = 1;
        while (s < SEARCH_COUNT && !(level[s - 1] < middle && level[s] >= middle)) ++s;
        if (s == SEARCH_COUNT) continue;
        const float out = SEARCH_OUT - (s - 1 + (middle - level[s - 1]) / (level[s] - level[s - 1])) * SEARCH_STEP;
        xs[found] = bx + edge.nx * out;
        ys[found] = by + edge.ny * out;
        ++found;
    }

    const int needed = wanted / 2 > 6 ? wanted / 2 : 6;
    float limit = 1.0e9f;
    for (int pass = 0; pass < 4; ++pass) {
        float mx = 0.0f, my = 0.0f;
        int used = 0;
        for (int i = 0; i < found; ++i) {
            if (pass > 0 && fabsf(edge.nx * xs[i] + edge.ny * ys[i] - edge.c) > limit) continue;
            mx += xs[i]; my += ys[i]; ++used;
        }
        if (used < needed) return false;
        mx /= used; my /= used;

        float sxx = 0.0f, sxy = 0.0f, syy = 0.0f;
        for (int i = 0; i < found; ++i) {
            if (pass > 0 && fabsf(edge.nx * xs[i] + edge.ny * ys[i] - edge.c) > limit) continue;
            const float dx = xs[i] - mx, dy = ys[i] - my;
            sxx += dx * dx; sxy += dx * dy; syy += dy * dy;
        }
        // Direction of the smallest spread = normal of the line.
        const float angle = 0.5f * atan2f(2.0f * sxy, sxx - syy);
        float nx = -sinf(angle), ny = cosf(angle);
        if (nx * edge.nx + ny * edge.ny < 0.0f) { nx = -nx; ny = -ny; }
        edge.nx = nx;
        edge.ny = ny;
        edge.c = nx * mx + ny * my;

        const float across = nx * nx * sxx + 2.0f * nx * ny * sxy + ny * ny * syy;
        const float rms = sqrtf(maximum(across, 0.0f) / used);
        if (pass == 3) return rms <= MAX_EDGE_RMS;
        limit = maximum(0.6f, 2.0f * rms);
    }
    return false;
}

int OpenFIREScreenQuad::quad(const uint8_t* image, const Region& region, Result& result) {
    const int hullCount = hull(region);
    if (hullCount < 3) return 0;
    uint16_t corners[MAX_POLYGON];
    float tolerance = 0.0f;
    const int sides = polygon(hullCount, corners, tolerance);
    if (sides < 3) return 0;

    float perimeter = 0.0f;
    for (int i = 0; i < sides; ++i) {
        const Point& a = points[corners[i]];
        const Point& b = points[corners[(i + 1) % sides]];
        perimeter += sqrtf((float)((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y)));
    }

    // Long sides are screen edges or cuts at the side of the frame. Short ones are rounded corners.
    Edge edges[MAX_POLYGON];
    int count = 0, real = 0;
    const float shortest = maximum(8.0f, 0.06f * perimeter);
    for (int i = 0; i < sides; ++i) {
        const Point& a = points[corners[i]];
        const Point& b = points[corners[(i + 1) % sides]];
        const float dx = (float)(b.x - a.x), dy = (float)(b.y - a.y);
        const float length = sqrtf(dx * dx + dy * dy);
        const bool clipped = clippedEdge(a, b, tolerance);
        if (length < shortest && !clipped) continue;
        // The outline runs clockwise on the image (y down): the outside is on the left.
        edges[count++] = {(float)a.x, (float)a.y, (float)b.x, (float)b.y, dy / length, -dx / length, 0.0f, clipped};
        if (!clipped) ++real;
    }
    if (real < 2 || real > 4 || (real == count && real != 4)) return 0;

    for (int i = 0; i < count; ++i)
        if (!edges[i].clipped && !refine(image, edges[i])) return 0;

    int found = 0;
    for (int i = 0; i < count; ++i) {
        const Edge& a = edges[i];
        const Edge& b = edges[(i + 1) % count];
        if (a.clipped || b.clipped) continue;
        const float determinant = a.nx * b.ny - a.ny * b.nx;
        // Neighbouring edges of a screen seen from where one can play meet at 25 degrees at least.
        if (determinant < 0.42f) return 0;
        const float x = (a.c * b.ny - b.c * a.ny) / determinant;
        const float y = (a.nx * b.c - b.nx * a.c) / determinant;
        const float reach = 4.0f + 0.05f * perimeter;
        if (fabsf(x - a.qx) > reach || fabsf(y - a.qy) > reach ||
            fabsf(x - b.px) > reach || fabsf(y - b.py) > reach) return 0;
        if (x < 0.0f || y < 0.0f || x > (float)(w - 1) || y > (float)(h - 1)) continue;
        result.x[found] = x;
        result.y[found] = y;
        ++found;
    }
    return found;
}

bool OpenFIREScreenQuad::detect(const uint8_t* image, Result& result) {
    result = {};
    if (runs == nullptr || image == nullptr) return false;
    const int level = threshold(image);
    if (level < 0) return false;
    result.threshold = (uint8_t)level;
    if (!findRuns(image, level)) return false;

    Region regions[MAX_REGIONS];
    const int count = findRegions(regions);
    for (int i = 0; i < count; ++i) {
        // Part of the picture inside a larger outline that was refused: no corners are better than wrong ones.
        bool inside = false;
        for (int j = 0; j < i && !inside; ++j)
            inside = regions[i].x0 >= regions[j].x0 && regions[i].x1 <= regions[j].x1 &&
                     regions[i].y0 >= regions[j].y0 && regions[i].y1 <= regions[j].y1;
        if (inside) continue;
        const int found = quad(image, regions[i], result);
        if (found > 0) {
            result.count = (uint8_t)found;
            return true;
        }
    }
    return false;
}
