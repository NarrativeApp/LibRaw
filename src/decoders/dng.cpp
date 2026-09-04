/* -*- C++ -*-
 * Copyright 2019-2025 LibRaw LLC (info@libraw.org)
 *
 LibRaw uses code from dcraw.c -- Dave Coffin's raw photo decoder,
 dcraw.c is copyright 1997-2018 by Dave Coffin, dcoffin a cybercom o net.
 LibRaw do not use RESTRICTED code from dcraw.c

 LibRaw is free software; you can redistribute it and/or modify
 it under the terms of the one of two licenses as you choose:

1. GNU LESSER GENERAL PUBLIC LICENSE version 2.1
   (See file LICENSE.LGPL provided in LibRaw distribution archive for details).

2. COMMON DEVELOPMENT AND DISTRIBUTION LICENSE (CDDL) Version 1.0
   (See file LICENSE.CDDL provided in LibRaw distribution archive for details).

 */

#include "../../internal/dcraw_defs.h"

void LibRaw::vc5_dng_load_raw_placeholder()
{
    // placeholder only, real decoding implemented in GPR SDK
    if(!dng_version)
    	throw LIBRAW_EXCEPTION_IO_EOF; // never reached
    throw LIBRAW_EXCEPTION_UNSUPPORTED_FORMAT;
}
/* Process-wide JPEG XL decoder, registered by the host via
   libraw_set_jxl_decoder(). NULL means no decoder, and JPEG XL DNGs stay
   unsupported exactly as they were before this hook existed. */
static libraw_jxl_decoder_callback s_jxl_decoder = NULL;

/* The public libraw_set_jxl_decoder() / libraw_have_jxl_decoder() entry
   points live in libraw_c_api.cpp with the rest of the C API and forward to
   these. */
void LibRaw::setJxlDecoder(libraw_jxl_decoder_callback cb)
{
  s_jxl_decoder = cb;
}

int LibRaw::haveJxlDecoder()
{
  return s_jxl_decoder != NULL;
}

/* JPEG XL compressed DNG (compression 52546), DNG 1.7 and later.

   Structurally the same walk as lossless_dng_load_raw(): step through the
   segments, decode each, and hand its samples to adobe_copy_pixel() at the
   segment's position in the tile grid. The difference is that the decoder is
   given whole buffers rather than a stream, so each segment's length has to
   come from the TileByteCounts/StripByteCounts array rather than being
   discovered while decoding.

   Samples go through adobe_copy_pixel() rather than being written straight
   into image[] for three reasons: it dispatches to raw_image for the CFA and
   single-colour shapes unpack() allocates that way, it writes at raw-sensor
   coordinates so unpack() can apply the ActiveArea margins afterwards, and it
   applies curve[], which a JPEG XL DNG carrying a LinearizationTable needs
   exactly as a lossless one does. */
void LibRaw::jxl_dng_load_raw()
{
  if (!s_jxl_decoder)
    throw LIBRAW_EXCEPTION_UNSUPPORTED_FORMAT;
  /* unpack() allocates raw_image for a CFA mosaic or a single-colour image
     and image for everything else. adobe_copy_pixel() writes to whichever is
     present, so either will do - but one has to be. */
  if (!image && !raw_image)
    throw LIBRAW_EXCEPTION_IO_CORRUPT;
  /* adobe_copy_pixel() writes tiff_samples channels into a ushort[4] row. */
  if (tiff_samples < 1 || tiff_samples > 4)
    throw LIBRAW_EXCEPTION_UNSUPPORTED_FORMAT;
  /* Half-float JPEG XL is a legal DNG 1.7 shape and identify() routes it here
     regardless of SampleFormat, unlike compression 8. Nothing downstream is
     prepared for it: the callback is told nothing about sample format, and
     the samples would be copied into an integer buffer as though they were
     integers. Report it unsupported rather than succeeding with garbage. */
  if (is_floating_point())
    throw LIBRAW_EXCEPTION_UNSUPPORTED_FORMAT;


  /* The IFD being unpacked is the one the data offset points into - same
     idiom as is_floating_point(). Its `bytes` field holds the position of the
     byte-count array when there is more than one segment. */
  struct tiff_ifd_t *ifd = &tiff_ifd[0];
  while (ifd < &tiff_ifd[tiff_nifds] && ifd->offset != data_offset)
    ++ifd;
  if (ifd == &tiff_ifd[tiff_nifds])
    throw LIBRAW_EXCEPTION_IO_CORRUPT;

  /* RowInterleaveFactor and ColumnInterleaveFactor (DNG 1.2 and 1.7.1): the
     stored image is a grid of subimages, each holding every Fth row and/or
     column, and it is that grid the tile grid covers. DNG Converter writes a
     CFA mosaic this way for JPEG XL - both factors 2, so each 2x2 phase is
     its own quarter-size subimage, top-left phase top-left - because the
     codec has no notion of interleaved pixels. A stored position maps back
     to an image position below; with both factors 1 the map is the
     identity. The tags are not specific to JPEG XL, but no other LibRaw
     decoder reads them. */
  const unsigned row_f = ifd->row_interleave > 1 ? ifd->row_interleave : 1;
  const unsigned col_f = ifd->col_interleave > 1 ? ifd->col_interleave : 1;
  const bool interleaved = row_f > 1 || col_f > 1;
  const unsigned sub_h = (raw_height + row_f - 1) / row_f;
  const unsigned sub_w = (raw_width + col_f - 1) / col_f;

  /* A stripped image is the same grid one segment wide, so once the segment
     size is known the rest of the geometry is one formula for both.

     Both sources are unvalidated file data, so clamp before deriving anything
     from them. RowsPerStrip past the frame height is a common way of saying
     "one strip" - 65535 is a favourite - and taken literally it would size
     the segment buffer from the tag rather than from the image. */
  const bool tiled = tile_length < INT_MAX;
  const unsigned seg_width = tiled ? MIN(tile_width, raw_width) : raw_width;
  const unsigned seg_height =
      tiled ? MIN(tile_length, raw_height)
            : (ifd->rows_per_strip > 0
                   ? MIN((unsigned)ifd->rows_per_strip, raw_height)
                   : raw_height);
  if (!seg_width || !seg_height)
    throw LIBRAW_EXCEPTION_UNSUPPORTED_FORMAT;

  const unsigned across = (raw_width + seg_width - 1) / seg_width;
  const unsigned segments = across * ((raw_height + seg_height - 1) / seg_height);
  /* A degenerate tile size turns into a segment count bounded only by the
     frame size identify() permits, and the table below is read - and
     allocated - before any of the offsets can be checked against the file.
     Cap it the way tile_stripe_data_t::init() does. */
  if (segments < 1 || segments > 1000000)
    throw LIBRAW_EXCEPTION_IO_CORRUPT;

  /* Read the whole segment table up front: get4() moves the shared stream
     cursor, so doing it per segment costs two extra buffered reads each and
     interleaves badly with the payload reads. */
  std::vector<INT64> offsets(segments), lengths(segments);
  if (tiled)
  {
    /* `bytes` is the position of the TileByteCounts array. Zero means the tag
       was absent, and reading lengths from offset zero would produce the TIFF
       header rather than byte counts. */
    if (ifd->bytes <= 0)
      throw LIBRAW_EXCEPTION_IO_CORRUPT;
    fseek(ifp, data_offset, SEEK_SET);
    for (unsigned s = 0; s < segments; s++)
      offsets[s] = get4();
    fseek(ifp, ifd->bytes, SEEK_SET);
    for (unsigned s = 0; s < segments; s++)
      lengths[s] = get4();
  }
  else if ((unsigned)ifd->strip_offsets_count >= segments &&
           (unsigned)ifd->strip_byte_counts_count >= segments)
  {
    for (unsigned s = 0; s < segments; s++)
    {
      offsets[s] = ifd->strip_offsets[s];
      lengths[s] = ifd->strip_byte_counts[s];
    }
  }
  else if (segments == 1)
  {
    offsets[0] = data_offset;
    lengths[0] = ifd->bytes;
  }
  else
    throw LIBRAW_EXCEPTION_IO_CORRUPT;

  const INT64 fsize = ifp->size();
  size_t widest = 0;
  for (unsigned s = 0; s < segments; s++)
  {
    if (offsets[s] < 0 || lengths[s] <= 0 || offsets[s] + lengths[s] > fsize)
      throw LIBRAW_EXCEPTION_IO_CORRUPT;
    if ((size_t)lengths[s] > widest)
      widest = (size_t)lengths[s];
  }

  /* A tile is padded out to a multiple of 16 in each direction and comes back
     from the decoder at that padded size. Usually TileWidth and TileLength
     already say so, but tiff.cpp zeroes both for a single-tile IFD, which
     collapses the geometry above onto the frame - and a frame need not be a
     multiple of 16. Leave room for the padding either way rather than handing
     the decoder a buffer its output cannot fit into. */
  const size_t capacity = (size_t)((seg_width + 15) & ~15u) *
                          ((seg_height + 15) & ~15u) * tiff_samples;
  std::vector<ushort> pixels(capacity);
  std::vector<unsigned char> segment(widest);

  /* A lossy JPEG XL DNG stores its samples through the same per-plane
     MapPolynomial as a lossy JPEG one - a gamma-like encoding that
     OpcodeList2 undoes, without which the frame renders near white.
     lossy_dng_load_raw() evaluates it over 8-bit samples; these are 16-bit
     in the file's own scale, so it is evaluated over 0..maximum and the
     result kept in that scale. One table per plane, identity where a plane
     has no opcode. */
  std::vector<ushort> polytab;
  {
    double coeff[4][9];
    int deg[4];
    if (dng_map_polynomials(coeff, deg) > 0)
    {
      const unsigned maxv = maximum ? maximum : 0xffff;
      polytab.assign(4 * 65536, 0);
      for (unsigned c = 0; c < 4; c++)
        for (unsigned v = 0; v < 65536; v++)
        {
          double out = v;
          if (deg[c] >= 0)
          {
            const double x = MIN(v, maxv) / (double)maxv;
            double tot = 0;
            for (int j = 0; j <= deg[c]; j++)
              tot += coeff[c][j] * pow(x, j);
            out = tot * maxv;
          }
          polytab[c * 65536 + v] = (ushort)LIM((long)(out + 0.5), 0, 65535);
        }
    }
  }

  for (unsigned s = 0; s < segments; s++)
  {
    checkCancel();

    const size_t len = (size_t)lengths[s];
    fseek(ifp, offsets[s], SEEK_SET);
    if (fread(segment.data(), 1, len, ifp) != len)
      throw LIBRAW_EXCEPTION_IO_EOF;

    unsigned dw = 0, dh = 0, dc = 0;
    if (s_jxl_decoder(segment.data(), len, pixels.data(), capacity, &dw, &dh,
                      &dc) != 0)
      throw LIBRAW_EXCEPTION_DECODE_JPEG;
    /* The codestream carries one channel per TIFF sample - one for a CFA
       mosaic, three for a demosaiced LinearRaw frame - which is also what
       adobe_copy_pixel() consumes per pixel. The geometry only has to fit the
       buffer the decoder was given: a padded tile legitimately overhangs the
       frame, and adobe_copy_pixel() drops the overhang. */
    if (dc != (unsigned)tiff_samples || !dw || !dh ||
        (size_t)dw * dh * dc > capacity)
      throw LIBRAW_EXCEPTION_DECODE_JPEG;
    const unsigned nc = (unsigned)tiff_samples; /* == dc, checked above */

    const unsigned trow = (s / across) * seg_height;
    const unsigned tcol = (s % across) * seg_width;

    for (unsigned r = 0; r < dh; r++)
    {
      const unsigned srow = trow + r;
      if (srow >= (interleaved ? row_f * sub_h : raw_height))
        break;
      /* Raw-sensor coordinates: adobe_copy_pixel() drops anything past the
         raw frame, and unpack() applies the margins once the whole image is
         in. */
      ushort *rp = &pixels[(size_t)r * dw * nc];
      if (!polytab.empty())
        for (unsigned i = 0; i < dw * nc; i++)
          rp[i] = polytab[(i % nc) * 65536 + rp[i]];
      if (!interleaved)
      {
        for (unsigned col = 0; col < dw; col++)
          adobe_copy_pixel(srow, tcol + col, &rp);
        continue;
      }
      /* Subimage k holds the rows congruent to k mod F, in order. */
      const unsigned kr = srow / sub_h;
      const unsigned row = (srow - kr * sub_h) * row_f + kr;
      for (unsigned col = 0; col < dw; col++)
      {
        const unsigned scol = tcol + col;
        if (scol >= col_f * sub_w)
        {
          rp += nc; /* past the stored grid; nothing to place */
          continue;
        }
        const unsigned kc = scol / sub_w;
        adobe_copy_pixel(row, (scol - kc * sub_w) * col_f + kc, &rp);
      }
    }
  }
}

void LibRaw::adobe_copy_pixel(unsigned row, unsigned col, ushort **rp)
{
  int c;

  if (tiff_samples == 2 && shot_select)
    (*rp)++;
  if (raw_image)
  {
    if (row < raw_height && col < raw_width)
      RAW(row, col) = curve[**rp];
    *rp += tiff_samples;
  }
  else
  {
    if (row < raw_height && col < raw_width)
      FORC(int(tiff_samples))
    image[row * raw_width + col][c] = curve[(*rp)[c]];
    *rp += tiff_samples;
  }
  if (tiff_samples == 2 && shot_select)
    (*rp)--;
}
void LibRaw::lossless_dng_load_raw()
{
  unsigned trow = 0, tcol = 0, jwide, jrow, jcol, row, col, i, j;
  INT64 save;
  struct jhead jh;
  ushort *rp;

  int ss = shot_select;
  shot_select = libraw_internal_data.unpacker_data.dng_frames[LIM(ss,0,(LIBRAW_IFD_MAXCOUNT*2-1))] & 0xff;

  while (trow < raw_height)
  {
    checkCancel();
    save = ftell(ifp);
    if (tile_length < INT_MAX)
      fseek(ifp, get4(), SEEK_SET);
    if (!ljpeg_start(&jh, 0))
      break;
    jwide = jh.wide;
    if (filters || colors == 1)
      jwide *= jh.clrs;

    if(filters && (tiff_samples == 2)) // Fuji Super CCD
        jwide /= 2;
    try
    {
      switch (jh.algo)
      {
      case 0xc1:
        jh.vpred[0] = 16384;
        getbits(-1);
        for (jrow = 0; jrow + 7 < (unsigned)jh.high; jrow += 8)
        {
          checkCancel();
          for (jcol = 0; jcol + 7 < (unsigned)jh.wide; jcol += 8)
          {
            ljpeg_idct(&jh);
            rp = jh.idct;
            row = trow + jcol / tile_width + jrow * 2;
            col = tcol + jcol % tile_width;
            for (i = 0; i < 16; i += 2)
              for (j = 0; j < 8; j++)
                adobe_copy_pixel(row + i, col + j, &rp);
          }
        }
        break;
      case 0xc3:
        for (row = col = jrow = 0; jrow < (unsigned)jh.high; jrow++)
        {
          checkCancel();
          rp = ljpeg_row(jrow, &jh);
          if (tiff_samples == 1 && jh.clrs > 1 && jh.clrs * jwide == raw_width)
            for (jcol = 0; jcol < jwide * jh.clrs; jcol++)
            {
              adobe_copy_pixel(trow + row, tcol + col, &rp);
              if (++col >= tile_width || col >= raw_width)
                row += 1 + (col = 0);
            }
          else
            for (jcol = 0; jcol < jwide; jcol++)
            {
              adobe_copy_pixel(trow + row, tcol + col, &rp);
              if (++col >= tile_width || col >= raw_width)
                row += 1 + (col = 0);
            }
        }
      }
    }
    catch (...)
    {
      ljpeg_end(&jh);
      shot_select = ss;
      throw;
    }
    fseek(ifp, save + 4, SEEK_SET);
    if ((tcol += tile_width) >= raw_width)
      trow += tile_length + (tcol = 0);
    ljpeg_end(&jh);
  }
  shot_select = ss;
}

void LibRaw::packed_dng_load_raw()
{
  ushort *pixel, *rp;
  unsigned row, col;

  if (tile_length < INT_MAX)
  {
      packed_tiled_dng_load_raw();
      return;
  }

  int ss = shot_select;
  shot_select = libraw_internal_data.unpacker_data.dng_frames[LIM(ss,0,(LIBRAW_IFD_MAXCOUNT*2-1))] & 0xff;

  pixel = (ushort *)calloc(raw_width, tiff_samples * sizeof *pixel);
  try
  {
    for (row = 0; row < raw_height; row++)
    {
      checkCancel();
      if (tiff_bps == 16)
        read_shorts(pixel, raw_width * tiff_samples);
      else
      {
        getbits(-1);
        for (col = 0; col < raw_width * tiff_samples; col++)
          pixel[col] = getbits(tiff_bps);
      }
      for (rp = pixel, col = 0; col < raw_width; col++)
        adobe_copy_pixel(row, col, &rp);
    }
  }
  catch (...)
  {
    free(pixel);
    shot_select = ss;
    throw;
  }
  free(pixel);
  shot_select = ss;
}
#ifdef NO_JPEG
void LibRaw::lossy_dng_load_raw() {}
#else

static void jpegErrorExit_d(j_common_ptr /*cinfo*/)
{
  throw LIBRAW_EXCEPTION_DECODE_JPEG;
}
#endif

/* The MapPolynomial opcodes (id 8) of the OpcodeList2 at meta_offset, one
   per plane: a lossy DNG stores its samples through a gamma-like curve and
   this is what undoes it. Returns how many planes carry one; deg[] is -1 for
   the rest. The lossy JPEG and JPEG XL decoders share the parse and evaluate
   the polynomial over their own sample ranges. */
int LibRaw::dng_map_polynomials(double coeff[4][9], int deg[4])
{
  for (int c = 0; c < 4; c++)
    deg[c] = -1;
  if (!meta_offset)
    return 0;

  const unsigned sorder = order;
  int found = 0;
  fseek(ifp, meta_offset, SEEK_SET);
  order = 0x4d4d;
  unsigned ntags = get4();
  while (ntags--)
  {
    const unsigned opcode = get4();
    get4(); /* version */
    get4(); /* flags */
    if (opcode != 8)
    {
      fseek(ifp, get4(), SEEK_CUR); /* byte count, then the body */
      continue;
    }
    fseek(ifp, 20, SEEK_CUR); /* byte count, Top, Left, Bottom, Right */
    const unsigned c = get4();
    if (c > 3)
      break;
    fseek(ifp, 12, SEEK_CUR); /* Planes, RowPitch, ColPitch */
    const unsigned d = get4();
    if (d > 8)
      break;
    for (unsigned i = 0; i <= d; i++)
      coeff[c][i] = getreal(LIBRAW_EXIFTAG_TYPE_DOUBLE);
    deg[c] = (int)d;
    found++;
  }
  order = sorder;
  return found;
}

#ifdef NO_JPEG
#else

void LibRaw::lossy_dng_load_raw()
{
  if (!image)
    throw LIBRAW_EXCEPTION_IO_CORRUPT;
  struct jpeg_decompress_struct cinfo;

  unsigned i, j, c;
  unsigned trow = 0, tcol = 0, row, col;
  INT64 save = data_offset - 4;
  ushort cur[4][256];
  double coeff[4][9], tot;
  int deg[4];

  if (dng_map_polynomials(coeff, deg) > 0)
  {
    /* Samples are 8-bit here, so the curve is evaluated over 0..255 and
       lands on the full 16-bit range identify() set as maximum. A plane
       without an opcode is left as it came. */
    for (c = 0; c < 4; c++)
      for (i = 0; i < 256; i++)
      {
        if (deg[c] < 0)
        {
          cur[c][i] = (ushort)(i * 257);
          continue;
        }
        for (tot = j = 0; (int)j <= deg[c]; j++)
          tot += coeff[c][j] * pow(i / 255.0, (int)j);
        cur[c][i] = (ushort)(tot * 0xffff);
      }
  }
  else
  {
    gamma_curve(1 / 2.4, 12.92, 1, 255);
    FORC4 memcpy(cur[c], curve, sizeof cur[0]);
  }

  struct jpeg_error_mgr pub;
  cinfo.err = jpeg_std_error(&pub);
  pub.error_exit = jpegErrorExit_d;

  std::vector<JSAMPLE> buf;

  jpeg_create_decompress(&cinfo);

  while (trow < raw_height)
  {
    fseek(ifp, save += 4, SEEK_SET);
    if (tile_length < INT_MAX)
      fseek(ifp, get4(), SEEK_SET);
    if (libraw_internal_data.internal_data.input->jpeg_src(&cinfo) == -1)
    {
      jpeg_destroy_decompress(&cinfo);
      throw LIBRAW_EXCEPTION_DECODE_JPEG;
    }
    jpeg_read_header(&cinfo, TRUE);
    jpeg_start_decompress(&cinfo);
	if (cinfo.output_components != colors)
		throw LIBRAW_EXCEPTION_DECODE_JPEG;

	if (buf.size() < cinfo.output_width * cinfo.output_components)
		buf = std::vector<JSAMPLE>(cinfo.output_width * cinfo.output_components,0);

    try
    {
      JSAMPLE *buffer_array[1];
      buffer_array[0] = buf.data();
      while (cinfo.output_scanline < cinfo.output_height &&
             (row = trow + cinfo.output_scanline) < height)
      {
        checkCancel();
        jpeg_read_scanlines(&cinfo, buffer_array, 1);
        for (col = 0; col < cinfo.output_width && tcol + col < width; col++)
        {
          FORC(colors) image[row * width + tcol + col][c] = cur[c][buf[col*colors+c]];
        }
      }
    }
    catch (...)
    {
      jpeg_destroy_decompress(&cinfo);
      throw;
    }
    jpeg_abort_decompress(&cinfo);
    if ((tcol += tile_width) >= raw_width)
      trow += tile_length + (tcol = 0);
  }
  jpeg_destroy_decompress(&cinfo);
  maximum = 0xffff;
}
#endif
