/* -*- C++ -*-
 * JPEG XL DNG decoder-hook tests.
 *
 * LibRaw carries no JPEG XL decoder; jxl_dng_load_raw() delegates to one the
 * host registers with libraw_set_jxl_decoder(). What is worth testing is the
 * part LibRaw owns - the segment walk, the geometry it derives from the TIFF
 * tags, where the samples land, and what it refuses - none of which needs a
 * real codestream. So these tests write synthetic DNGs whose "codestream" is
 * a header naming a segment's geometry and position, and register a stub
 * decoder that fills the buffer from it. Every sample is then a known
 * function of its absolute raw coordinate, and a whole frame can be checked
 * exactly.
 *
 * Run with no arguments. Prints one line per case, reports every failure, and
 * exits non-zero if any case failed.
 */

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdarg>
#include <ctime>
#include <algorithm>
#include <string>
#include <vector>

#include "libraw/libraw.h"

/* ------------------------------------------------------------------ */
/* The sample pattern, keyed on absolute raw coordinates.              */
/* ------------------------------------------------------------------ */

/* Kept inside 14 bits so a linearization table can map it without clipping. */
static unsigned short pattern(unsigned row, unsigned col, unsigned ch)
{
  return (unsigned short)(((row * 7919u) + (col * 104729u) + (ch * 31u)) &
                          0x3fffu);
}

/* With RowInterleaveFactor / ColumnInterleaveFactor set, the stored image is
   a grid of subimages each holding every Fth row / column: subimage k holds
   the rows congruent to k mod F, stacked in order. The stub emits pattern()
   over the stored image's coordinates, so the value expected at image
   (row, col) is the pattern at the stored position it came from. */
static unsigned short stored_expected(unsigned row, unsigned col, unsigned W,
                                      unsigned H, unsigned rf, unsigned cf,
                                      unsigned ch)
{
  const unsigned sub_w = (W + cf - 1) / cf, sub_h = (H + rf - 1) / rf;
  return pattern(row / rf + (row % rf) * sub_h, col / cf + (col % cf) * sub_w,
                 ch);
}

/* ------------------------------------------------------------------ */
/* The stub decoder, and the fake codestream it reads.                 */
/* ------------------------------------------------------------------ */

/* A segment payload: magic, the geometry to report, and the raw coordinate of
   the segment's top-left corner so the stub can generate absolute-positioned
   samples. */
struct FakeSegment
{
  char magic[4]; /* "JXLT" */
  unsigned width, height, channels;
  unsigned trow, tcol;
};

static std::vector<unsigned char> fake_segment(unsigned w, unsigned h,
                                               unsigned c, unsigned trow,
                                               unsigned tcol)
{
  FakeSegment seg;
  memcpy(seg.magic, "JXLT", 4);
  seg.width = w;
  seg.height = h;
  seg.channels = c;
  seg.trow = trow;
  seg.tcol = tcol;
  std::vector<unsigned char> out(sizeof(seg));
  memcpy(out.data(), &seg, sizeof(seg));
  return out;
}

static int g_decode_calls = 0;
/* Largest out_samples the decoder was offered, so a test can assert that a
   bogus RowsPerStrip did not size the buffer. */
static size_t g_max_out_samples = 0;

static int stub_decoder(const unsigned char *data, size_t len,
                        unsigned short *out, size_t out_samples,
                        unsigned *width, unsigned *height, unsigned *channels)
{
  g_decode_calls++;
  if (out_samples > g_max_out_samples)
    g_max_out_samples = out_samples;

  if (len < sizeof(FakeSegment))
    return 1;
  FakeSegment seg;
  memcpy(&seg, data, sizeof(seg));
  if (memcmp(seg.magic, "JXLT", 4))
    return 1;
  if ((size_t)seg.width * seg.height * seg.channels > out_samples)
    return 1; /* the buffer we were given cannot hold the segment */

  for (unsigned y = 0; y < seg.height; y++)
    for (unsigned x = 0; x < seg.width; x++)
      for (unsigned c = 0; c < seg.channels; c++)
        out[((size_t)y * seg.width + x) * seg.channels + c] =
            pattern(seg.trow + y, seg.tcol + x, c);

  *width = seg.width;
  *height = seg.height;
  *channels = seg.channels;
  return 0;
}

/* ------------------------------------------------------------------ */
/* A very small TIFF writer, enough for a single-IFD DNG.              */
/* ------------------------------------------------------------------ */

enum
{
  TT_BYTE = 1,
  TT_ASCII = 2,
  TT_SHORT = 3,
  TT_LONG = 4,
  TT_SRATIONAL = 10
};

static unsigned type_size(unsigned t)
{
  switch (t)
  {
  case TT_BYTE:
  case TT_ASCII:
    return 1;
  case TT_SHORT:
    return 2;
  case TT_LONG:
    return 4;
  case TT_SRATIONAL:
    return 8;
  }
  return 0;
}

struct Tag
{
  unsigned id, type, count;
  std::vector<unsigned char> payload;
  bool operator<(const Tag &o) const { return id < o.id; }
};

class DngWriter
{
public:
  void add_short(unsigned id, const std::vector<unsigned short> &v)
  {
    Tag t;
    t.id = id;
    t.type = TT_SHORT;
    t.count = (unsigned)v.size();
    t.payload.resize(v.size() * 2);
    for (size_t i = 0; i < v.size(); i++)
      put2(&t.payload[i * 2], v[i]);
    tags.push_back(t);
  }
  void add_long(unsigned id, const std::vector<unsigned> &v)
  {
    Tag t;
    t.id = id;
    t.type = TT_LONG;
    t.count = (unsigned)v.size();
    t.payload.resize(v.size() * 4);
    for (size_t i = 0; i < v.size(); i++)
      put4(&t.payload[i * 4], v[i]);
    tags.push_back(t);
  }
  void add_byte(unsigned id, const std::vector<unsigned char> &v)
  {
    Tag t;
    t.id = id;
    t.type = TT_BYTE;
    t.count = (unsigned)v.size();
    t.payload = v;
    tags.push_back(t);
  }
  void add_ascii(unsigned id, const char *s)
  {
    Tag t;
    t.id = id;
    t.type = TT_ASCII;
    t.count = (unsigned)strlen(s) + 1;
    t.payload.assign(s, s + t.count);
    tags.push_back(t);
  }
  void add_srational(unsigned id, const std::vector<int> &num, int den)
  {
    Tag t;
    t.id = id;
    t.type = TT_SRATIONAL;
    t.count = (unsigned)num.size();
    t.payload.resize(num.size() * 8);
    for (size_t i = 0; i < num.size(); i++)
    {
      put4(&t.payload[i * 8], (unsigned)num[i]);
      put4(&t.payload[i * 8 + 4], (unsigned)den);
    }
    tags.push_back(t);
  }

  /* An OpcodeList2 holding one degree-1 MapPolynomial per plane, all with
     the same coefficients. Big-endian throughout, as the DNG spec requires
     for opcode lists. */
  void add_map_polynomials(unsigned planes, double c0, double c1,
                           unsigned height, unsigned width)
  {
    std::vector<unsigned char> b;
    put4be(b, planes);
    for (unsigned p = 0; p < planes; p++)
    {
      put4be(b, 8);      /* MapPolynomial */
      put4be(b, 0x01030000); /* DNG version the opcode needs */
      put4be(b, 0);      /* flags */
      put4be(b, 36 + 16); /* parameter bytes: 9 longs + 2 doubles */
      put4be(b, 0);      /* Top */
      put4be(b, 0);      /* Left */
      put4be(b, height); /* Bottom */
      put4be(b, width);  /* Right */
      put4be(b, p);      /* Plane */
      put4be(b, 1);      /* Planes */
      put4be(b, 1);      /* RowPitch */
      put4be(b, 1);      /* ColPitch */
      put4be(b, 1);      /* Degree */
      put8be(b, c0);
      put8be(b, c1);
    }
    add_byte(0xc741, b);
  }

  /* Segments are added before write(); their offsets are patched into the
     tags named by segment_offsets_tag / segment_counts_tag. */
  void add_segment(const std::vector<unsigned char> &bytes)
  {
    segments.push_back(bytes);
  }

  /* Writes the file. `offsets_tag` is 0x0111 (StripOffsets) or 0x0144
     (TileOffsets); `counts_tag` the matching byte-counts tag. Pass
     counts_tag 0 to omit the byte-counts tag entirely. */
  bool write(const std::string &path, unsigned offsets_tag,
             unsigned counts_tag)
  {
    /* Layout: header (8) | segment payloads | IFD | out-of-line tag data.
       Segments come first so their offsets are known before the IFD is
       written. */
    std::vector<unsigned char> file(8, 0);
    file[0] = 'I';
    file[1] = 'I';
    put2(&file[2], 42);
    put4(&file[4], 8); /* IFD0 offset, patched below */

    std::vector<unsigned> seg_offsets, seg_counts;
    for (size_t i = 0; i < segments.size(); i++)
    {
      seg_offsets.push_back((unsigned)file.size());
      seg_counts.push_back((unsigned)segments[i].size());
      file.insert(file.end(), segments[i].begin(), segments[i].end());
      if (file.size() & 1)
        file.push_back(0);
    }
    if (!segments.empty())
    {
      add_long(offsets_tag, seg_offsets);
      if (counts_tag)
        add_long(counts_tag, seg_counts);
    }

    std::sort(tags.begin(), tags.end());

    const unsigned ifd_offset = (unsigned)file.size();
    put4(&file[4], ifd_offset);
    const unsigned ifd_bytes = 2 + 12 * (unsigned)tags.size() + 4;
    unsigned data_cursor = ifd_offset + ifd_bytes;

    std::vector<unsigned char> ifd(ifd_bytes, 0);
    put2(&ifd[0], (unsigned short)tags.size());
    std::vector<unsigned char> outline;
    for (size_t i = 0; i < tags.size(); i++)
    {
      unsigned char *e = &ifd[2 + 12 * i];
      put2(e, tags[i].id);
      put2(e + 2, tags[i].type);
      put4(e + 4, tags[i].count);
      const unsigned bytes = tags[i].count * type_size(tags[i].type);
      if (bytes <= 4)
      {
        memcpy(e + 8, tags[i].payload.data(), bytes);
      }
      else
      {
        put4(e + 8, data_cursor + (unsigned)outline.size());
        outline.insert(outline.end(), tags[i].payload.begin(),
                       tags[i].payload.end());
        if (outline.size() & 1)
          outline.push_back(0);
      }
    }
    file.insert(file.end(), ifd.begin(), ifd.end());
    file.insert(file.end(), outline.begin(), outline.end());

    FILE *f = fopen(path.c_str(), "wb");
    if (!f)
      return false;
    const bool ok = fwrite(file.data(), 1, file.size(), f) == file.size();
    fclose(f);
    return ok;
  }

private:
  static void put4be(std::vector<unsigned char> &b, unsigned v)
  {
    b.push_back((unsigned char)(v >> 24));
    b.push_back((unsigned char)(v >> 16));
    b.push_back((unsigned char)(v >> 8));
    b.push_back((unsigned char)v);
  }
  static void put8be(std::vector<unsigned char> &b, double d)
  {
    unsigned char raw[8];
    memcpy(raw, &d, 8);
    /* host is little-endian on every platform this runs on */
    for (int i = 7; i >= 0; i--)
      b.push_back(raw[i]);
  }
  static void put2(unsigned char *p, unsigned v)
  {
    p[0] = (unsigned char)(v & 0xff);
    p[1] = (unsigned char)((v >> 8) & 0xff);
  }
  static void put4(unsigned char *p, unsigned v)
  {
    p[0] = (unsigned char)(v & 0xff);
    p[1] = (unsigned char)((v >> 8) & 0xff);
    p[2] = (unsigned char)((v >> 16) & 0xff);
    p[3] = (unsigned char)((v >> 24) & 0xff);
  }

  std::vector<Tag> tags;
  std::vector<std::vector<unsigned char> > segments;
};

/* The tags every case shares. `phint` is 32803 for a CFA mosaic or 34892 for
   a demosaiced LinearRaw frame. */
static void add_common_tags(DngWriter &w, unsigned width, unsigned height,
                            unsigned samples, unsigned phint,
                            unsigned white_level)
{
  w.add_long(0x00fe, std::vector<unsigned>(1, 0)); /* NewSubFileType */
  w.add_long(0x0100, std::vector<unsigned>(1, width));
  w.add_long(0x0101, std::vector<unsigned>(1, height));
  w.add_short(0x0102, std::vector<unsigned short>(samples, 16)); /* BitsPerSample */
  w.add_short(0x0103, std::vector<unsigned short>(1, 52546));    /* Compression */
  w.add_short(0x0106, std::vector<unsigned short>(1, (unsigned short)phint));
  w.add_ascii(0x010f, "Narrative");
  w.add_ascii(0x0110, "JXL Test Camera");
  w.add_short(0x0115, std::vector<unsigned short>(1, (unsigned short)samples));
  w.add_short(0x011c, std::vector<unsigned short>(1, 1)); /* PlanarConfiguration */

  if (phint == 32803)
  {
    unsigned short dim[2] = {2, 2};
    w.add_short(0x828d, std::vector<unsigned short>(dim, dim + 2));
    unsigned char cfa[4] = {0, 1, 1, 2}; /* RGGB */
    w.add_byte(0x828e, std::vector<unsigned char>(cfa, cfa + 4));
  }

  unsigned char ver[4] = {1, 7, 0, 0};
  w.add_byte(0xc612, std::vector<unsigned char>(ver, ver + 4)); /* DNGVersion */
  unsigned char bver[4] = {1, 7, 0, 0};
  w.add_byte(0xc613, std::vector<unsigned char>(bver, bver + 4)); /* DNGBackwardVersion */
  w.add_ascii(0xc614, "JXL Test Camera");
  w.add_long(0xc61a, std::vector<unsigned>(1, 0));           /* BlackLevel */
  w.add_long(0xc61d, std::vector<unsigned>(1, white_level)); /* WhiteLevel */

  /* A plausible ColorMatrix1; DNG parsing wants one present. */
  int cm[9] = {6000, -2000, -500, -1000, 8000, 2000, -200, 1000, 5000};
  w.add_srational(0xc621, std::vector<int>(cm, cm + 9), 10000);
}

/* RowInterleaveFactor / ColumnInterleaveFactor; 1 means leave the tag out,
   as a writer would. */
static void add_interleave(DngWriter &w, unsigned rf, unsigned cf)
{
  if (rf > 1)
    w.add_long(0xc71f, std::vector<unsigned>(1, rf));
  if (cf > 1)
    w.add_long(0xcd43, std::vector<unsigned>(1, cf));
}

/* ------------------------------------------------------------------ */
/* Assertions                                                          */
/* ------------------------------------------------------------------ */

static int g_failures = 0;
static const char *g_case = "";

static void fail(const char *fmt, ...)
{
  va_list ap;
  fprintf(stderr, "  FAIL [%s] ", g_case);
  va_start(ap, fmt);
  vfprintf(stderr, fmt, ap);
  va_end(ap);
  fprintf(stderr, "\n");
  g_failures++;
}

#define CHECK(cond, ...)                                                      \
  do                                                                          \
  {                                                                           \
    if (!(cond))                                                              \
      fail(__VA_ARGS__);                                                      \
  } while (0)

static std::string tmp_path(const char *name)
{
  const char *dir = getenv("TMPDIR");
  std::string d = dir && *dir ? dir : "/tmp";
  if (d[d.size() - 1] != '/')
    d += '/';
  return d + "libraw_jxl_" + name + ".dng";
}

/* ------------------------------------------------------------------ */
/* Cases                                                               */
/* ------------------------------------------------------------------ */

/* A CFA mosaic frame, the shape DNG Converter's -losslessJXL produces from a
   camera raw. unpack() allocates raw_image rather than image for it, so the
   decoder has to write through adobe_copy_pixel() to reach the right buffer,
   and the samples arrive as 2x2 phase planes that have to be re-interleaved.
   Striped, several strips, so the segment walk is exercised too. */
static void test_cfa_striped()
{
  g_case = "cfa_striped";
  const unsigned W = 64, H = 48, ROWS_PER_STRIP = 16;
  DngWriter w;
  add_common_tags(w, W, H, 1, 32803, 16383);
  add_interleave(w, 2, 2);
  w.add_long(0x0116, std::vector<unsigned>(1, ROWS_PER_STRIP));
  for (unsigned trow = 0; trow < H; trow += ROWS_PER_STRIP)
    w.add_segment(fake_segment(W, ROWS_PER_STRIP, 1, trow, 0));
  const std::string path = tmp_path("cfa_striped");
  if (!w.write(path, 0x0111, 0x0117))
    return fail("could not write %s", path.c_str());

  LibRaw p;
  CHECK(p.open_file(path.c_str()) == LIBRAW_SUCCESS, "open_file failed");
  const int rc = p.unpack();
  CHECK(rc == LIBRAW_SUCCESS, "unpack returned %s", LibRaw::strerror(rc));
  if (rc != LIBRAW_SUCCESS)
    return;
  CHECK(p.imgdata.rawdata.raw_image != NULL,
        "expected a Bayer buffer, got none");
  if (!p.imgdata.rawdata.raw_image)
    return;
  const libraw_image_sizes_t &S = p.imgdata.rawdata.sizes;
  CHECK(S.raw_width == W && S.raw_height == H, "raw size %ux%u, expected %ux%u",
        S.raw_width, S.raw_height, W, H);
  unsigned bad = 0;
  for (unsigned r = 0; r < H && bad < 4; r++)
    for (unsigned c = 0; c < W && bad < 4; c++)
    {
      const unsigned short got = p.imgdata.rawdata.raw_image[r * S.raw_width + c];
      if (got != stored_expected(r, c, W, H, 2, 2, 0))
      {
        fail("pixel (%u,%u) = %u, expected %u", r, c, got,
             stored_expected(r, c, W, H, 2, 2, 0));
        bad++;
      }
    }
  /* The DNG's WhiteLevel has to survive the unpack. */
  CHECK(p.imgdata.rawdata.color.maximum == 16383,
        "maximum = %u, expected the file's WhiteLevel 16383",
        p.imgdata.rawdata.color.maximum);
}

/* Shared body for the interleave geometry cases: every in-frame pixel must
   come back as the sample stored at its interleaved position. */
static void check_interleaved_frame(const char *name, unsigned W, unsigned H,
                                    unsigned samples, unsigned rf,
                                    unsigned cf, unsigned tile_w,
                                    unsigned tile_h)
{
  DngWriter w;
  add_common_tags(w, W, H, samples, samples == 1 ? 32803 : 34892,
                  samples == 1 ? 16383 : 65535);
  add_interleave(w, rf, cf);
  w.add_long(0x0142, std::vector<unsigned>(1, tile_w));
  w.add_long(0x0143, std::vector<unsigned>(1, tile_h));
  for (unsigned trow = 0; trow < H; trow += tile_h)
    for (unsigned tcol = 0; tcol < W; tcol += tile_w)
      w.add_segment(fake_segment(tile_w, tile_h, samples, trow, tcol));
  const std::string path = tmp_path(name);
  if (!w.write(path, 0x0144, 0x0145))
    return fail("could not write %s", path.c_str());

  LibRaw p;
  CHECK(p.open_file(path.c_str()) == LIBRAW_SUCCESS, "open_file failed");
  const int rc = p.unpack();
  CHECK(rc == LIBRAW_SUCCESS, "unpack returned %s", LibRaw::strerror(rc));
  if (rc != LIBRAW_SUCCESS)
    return;
  const libraw_image_sizes_t &S = p.imgdata.rawdata.sizes;
  unsigned bad = 0;
  for (unsigned r = 0; r < H && bad < 4; r++)
    for (unsigned c = 0; c < W && bad < 4; c++)
      for (unsigned ch = 0; ch < samples && bad < 4; ch++)
      {
        const unsigned short got =
            samples == 1
                ? p.imgdata.rawdata.raw_image[r * S.raw_width + c]
                : p.imgdata.rawdata.color4_image[r * S.raw_width + c][ch];
        const unsigned short want = stored_expected(r, c, W, H, rf, cf, ch);
        if (got != want)
        {
          fail("pixel (%u,%u,%u) = %u, expected %u", r, c, ch, got, want);
          bad++;
        }
      }
}

/* No interleave tags: a CFA mosaic stored as a mosaic, which the identity
   map has to leave alone. The shape a writer that does not use the tags
   produces. */
static void test_cfa_not_interleaved()
{
  g_case = "cfa_not_interleaved";
  check_interleaved_frame("cfa_plain", 64, 48, 1, 1, 1, 32, 32);
}

/* Tiles that straddle the subimage boundaries: 48-wide tiles over 32-wide
   subimages, 32-tall tiles over 24-tall, so every tile but the first holds
   samples from two or four of them. This is the shape DNG Converter
   produces - its tile size is chosen without regard to the subimages. */
static void test_cfa_tiles_straddle_planes()
{
  g_case = "cfa_tiles_straddle_planes";
  check_interleaved_frame("cfa_straddle", 64, 48, 1, 2, 2, 48, 32);
}

/* An odd-sized frame: subimages are ceil(W/F) x ceil(H/F), so the later
   ones have a column and a row of padding that map outside the frame and
   must be dropped rather than placed. */
static void test_cfa_odd_frame()
{
  g_case = "cfa_odd_frame";
  check_interleaved_frame("cfa_odd", 65, 47, 1, 2, 2, 32, 32);
}

/* The tags are independent: rows only, three fields. */
static void test_row_interleave_only()
{
  g_case = "row_interleave_only";
  check_interleaved_frame("rows_only", 64, 48, 1, 3, 1, 64, 16);
}

/* Nothing ties interleaving to CFA data: a three-sample LinearRaw frame
   with both factors set has every sample of a pixel moved together. */
static void test_linear_interleaved()
{
  g_case = "linear_interleaved";
  check_interleaved_frame("linear_interleaved", 64, 48, 3, 2, 2, 32, 32);
}

/* A demosaiced LinearRaw frame with an ActiveArea, tiled. The margins have to
   survive, and the samples have to land at raw-sensor coordinates so the
   crop lands where the file says. */
static void test_linear_tiled_margins()
{
  g_case = "linear_tiled_margins";
  const unsigned W = 96, H = 64, TW = 32, TH = 32;
  const unsigned TOP = 8, LEFT = 16;
  DngWriter w;
  add_common_tags(w, W, H, 3, 34892, 65535);
  w.add_long(0x0142, std::vector<unsigned>(1, TW));
  w.add_long(0x0143, std::vector<unsigned>(1, TH));
  unsigned aa[4] = {TOP, LEFT, H, W}; /* ActiveArea: top,left,bottom,right */
  w.add_long(0xc68d, std::vector<unsigned>(aa, aa + 4));
  for (unsigned trow = 0; trow < H; trow += TH)
    for (unsigned tcol = 0; tcol < W; tcol += TW)
      w.add_segment(fake_segment(TW, TH, 3, trow, tcol));
  const std::string path = tmp_path("linear_tiled_margins");
  if (!w.write(path, 0x0144, 0x0145))
    return fail("could not write %s", path.c_str());

  LibRaw p;
  CHECK(p.open_file(path.c_str()) == LIBRAW_SUCCESS, "open_file failed");
  const int rc = p.unpack();
  CHECK(rc == LIBRAW_SUCCESS, "unpack returned %s", LibRaw::strerror(rc));
  if (rc != LIBRAW_SUCCESS)
    return;
  const libraw_image_sizes_t &S = p.imgdata.rawdata.sizes;
  CHECK(S.top_margin == TOP && S.left_margin == LEFT,
        "margins (%u,%u), expected (%u,%u) - a decoder that does not declare "
        "ADOBECOPYPIXEL has them zeroed",
        S.top_margin, S.left_margin, TOP, LEFT);
  CHECK(S.raw_width == W && S.raw_height == H, "raw size %ux%u, expected %ux%u",
        S.raw_width, S.raw_height, W, H);
  CHECK(p.imgdata.rawdata.color4_image != NULL, "expected a 4-colour buffer");
  if (!p.imgdata.rawdata.color4_image)
    return;
  unsigned bad = 0;
  for (unsigned r = 0; r < H && bad < 4; r++)
    for (unsigned c = 0; c < W && bad < 4; c++)
      for (unsigned ch = 0; ch < 3 && bad < 4; ch++)
      {
        const unsigned short got =
            p.imgdata.rawdata.color4_image[r * S.raw_width + c][ch];
        if (got != pattern(r, c, ch))
        {
          fail("pixel (%u,%u,%u) = %u, expected %u", r, c, ch, got,
               pattern(r, c, ch));
          bad++;
        }
      }
}

/* A LinearizationTable has to be applied. DNG Converter emits JPEG XL files
   carrying one - a lossless transcode of a lossy-compressed NEF, for
   instance - and every other integer DNG decoder maps through curve[]. */
static void test_linearization_table()
{
  g_case = "linearization_table";
  const unsigned W = 64, H = 32;
  /* An invertible, obviously non-identity map over the pattern's 14-bit
     range: table[i] = 16383 - i. */
  std::vector<unsigned short> table(16384);
  for (size_t i = 0; i < table.size(); i++)
    table[i] = (unsigned short)(16383 - i);

  DngWriter w;
  add_common_tags(w, W, H, 1, 32803, 16383);
  w.add_long(0x0116, std::vector<unsigned>(1, H));
  w.add_short(0xc618, table);
  w.add_segment(fake_segment(W, H, 1, 0, 0));
  const std::string path = tmp_path("linearization_table");
  if (!w.write(path, 0x0111, 0x0117))
    return fail("could not write %s", path.c_str());

  LibRaw p;
  CHECK(p.open_file(path.c_str()) == LIBRAW_SUCCESS, "open_file failed");
  const int rc = p.unpack();
  CHECK(rc == LIBRAW_SUCCESS, "unpack returned %s", LibRaw::strerror(rc));
  if (rc != LIBRAW_SUCCESS || !p.imgdata.rawdata.raw_image)
    return;
  const libraw_image_sizes_t &S = p.imgdata.rawdata.sizes;
  unsigned bad = 0;
  for (unsigned r = 0; r < H && bad < 4; r++)
    for (unsigned c = 0; c < W && bad < 4; c++)
    {
      const unsigned short raw = pattern(r, c, 0);
      const unsigned short want = table[raw];
      const unsigned short got = p.imgdata.rawdata.raw_image[r * S.raw_width + c];
      if (got != want)
      {
        fail("pixel (%u,%u) = %u, expected the curve-mapped %u (raw %u)", r, c,
             got, want, raw);
        bad++;
      }
    }
}

/* A lossy LinearRaw frame carries a MapPolynomial per plane in OpcodeList2,
   a gamma-like encoding of the samples that has to be undone on the way in
   - lossy JPEG DNGs get this in lossy_dng_load_raw(), and without it a lossy
   JPEG XL frame renders near white. A degree-1 polynomial with slope 0.5
   makes the expected value obvious: every sample halved, in the file's own
   scale. */
static void test_map_polynomial()
{
  g_case = "map_polynomial";
  const unsigned W = 64, H = 32;
  DngWriter w;
  add_common_tags(w, W, H, 3, 34892, 65535);
  w.add_long(0x0116, std::vector<unsigned>(1, H));
  w.add_map_polynomials(3, 0.0, 0.5, H, W);
  w.add_segment(fake_segment(W, H, 3, 0, 0));
  const std::string path = tmp_path("map_polynomial");
  if (!w.write(path, 0x0111, 0x0117))
    return fail("could not write %s", path.c_str());

  LibRaw p;
  CHECK(p.open_file(path.c_str()) == LIBRAW_SUCCESS, "open_file failed");
  const int rc = p.unpack();
  CHECK(rc == LIBRAW_SUCCESS, "unpack returned %s", LibRaw::strerror(rc));
  if (rc != LIBRAW_SUCCESS || !p.imgdata.rawdata.color4_image)
    return;
  const libraw_image_sizes_t &S = p.imgdata.rawdata.sizes;
  unsigned bad = 0;
  for (unsigned r = 0; r < H && bad < 4; r++)
    for (unsigned c = 0; c < W && bad < 4; c++)
      for (unsigned ch = 0; ch < 3 && bad < 4; ch++)
      {
        const unsigned short raw = pattern(r, c, ch);
        const unsigned short want = (unsigned short)(0.5 * raw + 0.5);
        const unsigned short got =
            p.imgdata.rawdata.color4_image[r * S.raw_width + c][ch];
        if (got != want)
        {
          fail("pixel (%u,%u,%u) = %u, expected %u (raw %u through the "
               "polynomial)",
               r, c, ch, got, want, raw);
          bad++;
        }
      }
}

/* One tile, padded out to a multiple of 16 as TIFF requires. tiff.cpp zeroes
   TileWidth/TileLength for a single-tile IFD, so the geometry collapses onto
   the frame size - the decoder still has to be given room for the padding. */
static void test_padded_single_tile()
{
  g_case = "padded_single_tile";
  const unsigned W = 100, H = 76;      /* neither a multiple of 16 */
  const unsigned PW = 112, PH = 80;    /* padded tile */
  DngWriter w;
  add_common_tags(w, W, H, 3, 34892, 65535);
  w.add_long(0x0142, std::vector<unsigned>(1, PW));
  w.add_long(0x0143, std::vector<unsigned>(1, PH));
  w.add_segment(fake_segment(PW, PH, 3, 0, 0));
  const std::string path = tmp_path("padded_single_tile");
  if (!w.write(path, 0x0144, 0x0145))
    return fail("could not write %s", path.c_str());

  LibRaw p;
  CHECK(p.open_file(path.c_str()) == LIBRAW_SUCCESS, "open_file failed");
  const int rc = p.unpack();
  CHECK(rc == LIBRAW_SUCCESS,
        "unpack returned %s - a padded tile must be clipped, not rejected",
        LibRaw::strerror(rc));
  if (rc != LIBRAW_SUCCESS || !p.imgdata.rawdata.color4_image)
    return;
  const libraw_image_sizes_t &S = p.imgdata.rawdata.sizes;
  unsigned bad = 0;
  for (unsigned r = 0; r < H && bad < 4; r++)
    for (unsigned c = 0; c < W && bad < 4; c++)
    {
      const unsigned short got = p.imgdata.rawdata.color4_image[r * S.raw_width + c][1];
      if (got != pattern(r, c, 1))
      {
        fail("pixel (%u,%u) = %u, expected %u", r, c, got, pattern(r, c, 1));
        bad++;
      }
    }
}

/* "One strip" written as RowsPerStrip = 65535. Taken literally that sizes the
   segment buffer from the tag rather than the frame. */
static void test_huge_rows_per_strip()
{
  g_case = "huge_rows_per_strip";
  const unsigned W = 64, H = 48;
  DngWriter w;
  add_common_tags(w, W, H, 1, 32803, 16383);
  w.add_long(0x0116, std::vector<unsigned>(1, 65535));
  w.add_segment(fake_segment(W, H, 1, 0, 0));
  const std::string path = tmp_path("huge_rows_per_strip");
  if (!w.write(path, 0x0111, 0x0117))
    return fail("could not write %s", path.c_str());

  g_max_out_samples = 0;
  LibRaw p;
  CHECK(p.open_file(path.c_str()) == LIBRAW_SUCCESS, "open_file failed");
  const int rc = p.unpack();
  CHECK(rc == LIBRAW_SUCCESS, "unpack returned %s", LibRaw::strerror(rc));
  /* 16 rows of slack for the padding round-up, no more. */
  const size_t ceiling = (size_t)((W + 15) & ~15u) * ((H + 15) & ~15u);
  CHECK(g_max_out_samples <= ceiling,
        "segment buffer held %zu samples, expected at most %zu - RowsPerStrip "
        "was not clamped to the frame height",
        g_max_out_samples, ceiling);
}

/* A degenerate tile size gives a segment count bounded only by the frame
   size, and the offset tables are allocated and walked before any offset can
   be checked. It has to be refused, not allocated. */
static void test_degenerate_tile_size()
{
  g_case = "degenerate_tile_size";
  /* LinearRaw rather than CFA: a CFA frame is allocated as raw_image, and an
     older decoder that only handled image[] would bail out before reaching
     the segment table, hiding what this case is about. */
  const unsigned W = 4096, H = 4096;
  DngWriter w;
  add_common_tags(w, W, H, 3, 34892, 65535);
  w.add_long(0x0142, std::vector<unsigned>(1, 1));
  w.add_long(0x0143, std::vector<unsigned>(1, 1));
  /* Two, not one: tiff.cpp zeroes TileWidth/TileLength when TileOffsets has a
     single entry, which would collapse the geometry onto the frame and hide
     the case being tested. The file claims 16 million tiles and supplies two;
     the point is that the count is refused before the table is read. */
  w.add_segment(fake_segment(1, 1, 3, 0, 0));
  w.add_segment(fake_segment(1, 1, 3, 0, 1));
  const std::string path = tmp_path("degenerate_tile_size");
  if (!w.write(path, 0x0144, 0x0145))
    return fail("could not write %s", path.c_str());

  LibRaw p;
  CHECK(p.open_file(path.c_str()) == LIBRAW_SUCCESS, "open_file failed");
  const clock_t started = clock();
  const int rc = p.unpack();
  const double seconds = (double)(clock() - started) / CLOCKS_PER_SEC;
  CHECK(rc != LIBRAW_SUCCESS,
        "unpack succeeded on a 16-million-segment table; it should be capped");
  /* The cap makes this immediate. Without it the two 134 MB tables are
     allocated and the whole 16-million-entry offset array is read before the
     first offset can be range-checked: measured at 0.51s of CPU here against
     an unmeasurable amount with the cap in place. CPU time rather than wall
     clock, so a loaded machine does not move it. */
  CHECK(seconds < 0.25,
        "took %.2fs to refuse a degenerate tile size - the segment count is "
        "not being capped before the table is walked",
        seconds);
}

/* Half-float JPEG XL is a legal DNG 1.7 shape that identify() routes here
   regardless of SampleFormat. Nothing downstream can handle it. */
static void test_float_rejected()
{
  g_case = "float_rejected";
  const unsigned W = 64, H = 48;
  DngWriter w;
  /* LinearRaw, so nothing else about the file is unusual: without the
     sample-format check the frame decodes as though the half-floats were
     integers and reports success. */
  add_common_tags(w, W, H, 3, 34892, 65535);
  w.add_short(0x0153, std::vector<unsigned short>(3, 3)); /* SampleFormat: float */
  w.add_long(0x0116, std::vector<unsigned>(1, H));
  w.add_segment(fake_segment(W, H, 3, 0, 0));
  const std::string path = tmp_path("float_rejected");
  if (!w.write(path, 0x0111, 0x0117))
    return fail("could not write %s", path.c_str());

  LibRaw p;
  CHECK(p.open_file(path.c_str()) == LIBRAW_SUCCESS, "open_file failed");
  const int rc = p.unpack();
  CHECK(rc != LIBRAW_SUCCESS,
        "unpack succeeded on a half-float frame decoded as integers");
}

/* A tiled IFD with no TileByteCounts: seeking to offset zero for the lengths
   reads the TIFF header as though it were an array of byte counts. The
   garbage that produced happened to fail the file-size check anyway, so this
   case pins the behaviour down rather than catching a past regression. */
static void test_missing_byte_counts()
{
  g_case = "missing_byte_counts";
  const unsigned W = 64, H = 64, TW = 32, TH = 32;
  DngWriter w;
  add_common_tags(w, W, H, 1, 32803, 16383);
  w.add_long(0x0142, std::vector<unsigned>(1, TW));
  w.add_long(0x0143, std::vector<unsigned>(1, TH));
  for (unsigned trow = 0; trow < H; trow += TH)
    for (unsigned tcol = 0; tcol < W; tcol += TW)
      w.add_segment(fake_segment(TW, TH, 1, trow, tcol));
  const std::string path = tmp_path("missing_byte_counts");
  if (!w.write(path, 0x0144, 0)) /* no TileByteCounts */
    return fail("could not write %s", path.c_str());

  LibRaw p;
  CHECK(p.open_file(path.c_str()) == LIBRAW_SUCCESS, "open_file failed");
  const int rc = p.unpack();
  CHECK(rc != LIBRAW_SUCCESS,
        "unpack succeeded with no TileByteCounts to read lengths from");
}

/* With no decoder registered the file has to stay unsupported, and say so
   through get_decoder_info() as well as through unpack(). */
static void test_unregistered()
{
  g_case = "unregistered";
  const unsigned W = 64, H = 48;
  DngWriter w;
  add_common_tags(w, W, H, 1, 32803, 16383);
  w.add_long(0x0116, std::vector<unsigned>(1, H));
  w.add_segment(fake_segment(W, H, 1, 0, 0));
  const std::string path = tmp_path("unregistered");
  if (!w.write(path, 0x0111, 0x0117))
    return fail("could not write %s", path.c_str());

  libraw_set_jxl_decoder(NULL);
  CHECK(!libraw_have_jxl_decoder(), "haveJxlDecoder() true after clearing");
  {
    LibRaw p;
    CHECK(p.open_file(path.c_str()) == LIBRAW_SUCCESS, "open_file failed");
    libraw_decoder_info_t d;
    CHECK(p.get_decoder_info(&d) == LIBRAW_SUCCESS, "get_decoder_info failed");
    CHECK((d.decoder_flags & LIBRAW_DECODER_UNSUPPORTED_FORMAT) != 0,
          "decoder not reported unsupported with no host decoder");
    CHECK(p.unpack() != LIBRAW_SUCCESS, "unpack succeeded with no decoder");
  }
  libraw_set_jxl_decoder(stub_decoder);
  CHECK(libraw_have_jxl_decoder(), "haveJxlDecoder() false after registering");
  {
    LibRaw p;
    CHECK(p.open_file(path.c_str()) == LIBRAW_SUCCESS, "open_file failed");
    libraw_decoder_info_t d;
    CHECK(p.get_decoder_info(&d) == LIBRAW_SUCCESS, "get_decoder_info failed");
    CHECK((d.decoder_flags & LIBRAW_DECODER_UNSUPPORTED_FORMAT) == 0,
          "decoder still reported unsupported once one is registered");
    CHECK((d.decoder_flags & LIBRAW_DECODER_ADOBECOPYPIXEL) != 0,
          "ADOBECOPYPIXEL not declared; unpack() will zero the margins");
    CHECK((d.decoder_flags & LIBRAW_DECODER_HASCURVE) != 0,
          "HASCURVE not declared, but the curve is applied");
  }
}

int main()
{
  libraw_set_jxl_decoder(stub_decoder);

  struct
  {
    const char *name;
    void (*fn)();
  } cases[] = {
      {"cfa_striped", test_cfa_striped},
      {"cfa_not_interleaved", test_cfa_not_interleaved},
      {"cfa_tiles_straddle_planes", test_cfa_tiles_straddle_planes},
      {"cfa_odd_frame", test_cfa_odd_frame},
      {"row_interleave_only", test_row_interleave_only},
      {"linear_interleaved", test_linear_interleaved},
      {"linear_tiled_margins", test_linear_tiled_margins},
      {"linearization_table", test_linearization_table},
      {"map_polynomial", test_map_polynomial},
      {"padded_single_tile", test_padded_single_tile},
      {"huge_rows_per_strip", test_huge_rows_per_strip},
      {"degenerate_tile_size", test_degenerate_tile_size},
      {"float_rejected", test_float_rejected},
      {"missing_byte_counts", test_missing_byte_counts},
      {"unregistered", test_unregistered},
  };

  for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
  {
    const int before = g_failures;
    libraw_set_jxl_decoder(stub_decoder);
    cases[i].fn();
    printf("%-24s %s\n", cases[i].name,
           g_failures == before ? "ok" : "FAILED");
  }

  if (g_failures)
    fprintf(stderr, "\n%d failure(s)\n", g_failures);
  else
    printf("\nall %zu cases passed\n", sizeof(cases) / sizeof(cases[0]));
  return g_failures ? 1 : 0;
}
