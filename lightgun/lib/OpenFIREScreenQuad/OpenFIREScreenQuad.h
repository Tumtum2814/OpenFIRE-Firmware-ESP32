/*!
 * @file OpenFIREScreenQuad.h
 * @brief Finds the corners of a lit screen in an 8 bit grayscale frame.
 *
 * @copyright GNU Lesser General Public License
 *
 * The screen must be the brightest large object in view, which a short fixed exposure
 * gives, and its outline must be lit: a thin white border drawn around the game keeps it
 * so in dark scenes. Only the outline is used, so the picture inside does not matter.
 *
 * Steps: threshold, connected regions, convex hull, straight edges, sub-pixel line fit on
 * the frame itself, intersection of neighbouring edges. An edge cut by the side of the
 * frame is not a screen edge, so its corners are left out instead of being invented.
 *
 * Plain C++ with no Arduino dependency: see test/native.
 */

#ifndef OPENFIRE_SCREEN_QUAD_H
#define OPENFIRE_SCREEN_QUAD_H

#include <stdint.h>

class OpenFIREScreenQuad {
public:
    struct Result {
        float x[4];         // corners in pixels, pixel centres at whole numbers
        float y[4];
        uint8_t count;      // corners found (0..4), stored from index 0
        uint8_t threshold;  // gray level used, for tuning
    };

    OpenFIREScreenQuad() = default;
    ~OpenFIREScreenQuad() { end(); }
    OpenFIREScreenQuad(const OpenFIREScreenQuad&) = delete;
    OpenFIREScreenQuad& operator=(const OpenFIREScreenQuad&) = delete;

    /// Allocates the working memory for frames of this size (about 70 KB for 320 x 240).
    bool begin(int width, int height);
    void end();

    /// True when at least one corner was found. The result is always filled.
    bool detect(const uint8_t* image, Result& result);

private:
    struct Run { int16_t x0, x1, y; uint16_t parent; };
    struct Region { int16_t x0, y0, x1, y1; uint16_t root; };
    struct Point { int16_t x, y; };
    struct Edge { float px, py, qx, qy, nx, ny, c; bool clipped; };

    static constexpr int MAX_RUNS = 4096;
    static constexpr int MAX_REGIONS = 4;
    static constexpr int MAX_POLYGON = 16;

    int threshold(const uint8_t* image) const;
    bool findRuns(const uint8_t* image, int level);
    uint16_t findRoot(uint16_t run);
    void join(uint16_t a, uint16_t b);
    int findRegions(Region* regions);
    int hull(const Region& region);
    int polygon(int hullCount, uint16_t* corners, float& tolerance) const;
    bool clippedEdge(const Point& a, const Point& b, float tolerance) const;
    bool refine(const uint8_t* image, Edge& edge) const;
    float sample(const uint8_t* image, float x, float y) const;
    int quad(const uint8_t* image, const Region& region, Result& result);

    int w = 0;
    int h = 0;
    int runCount = 0;
    Run* runs = nullptr;
    int16_t* boxes = nullptr;    // bounding box of each root run: x0, y0, x1, y1
    Point* points = nullptr;     // hull vertices, in order around the outline
};

#endif // OPENFIRE_SCREEN_QUAD_H
