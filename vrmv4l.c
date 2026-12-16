/*
 * vrmv4l.c -- Minimal VRM (1.0 / 0.x) avatar viewer driven by a V4L2 webcam,
 *             with mouse orbit-drag + wheel zoom.
 *
 * Single-file C99 program.  System libraries: X11+GLX
 * (OpenGL 3.3 core) and libm.  PNG/JPEG decoding and the HUD bitmap font
 * are included in this file; no external image or font libraries are
 * required.  glTF/VRM parsing, skinning, morphing, face tracking and
 * rendering are implemented here.
 *
 * build: gcc -O2 -o vrmv4l vrmv4l.c -lGL -lX11 -lm
 *
 * This program renders VRM 1.0 (VRMC_vrm) avatars and also accepts legacy
 * VRM 0.x (VRM) files: 0.x models are rotated 180 deg about Y and their
 * humanoid/blendshape tables are mapped onto the 1.0 conventions.
 */
#define _GNU_SOURCE 1
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <stdint.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
#include <errno.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/select.h>
#include <sys/stat.h>
#include <linux/videodev2.h>
#include <X11/Xlib.h>
#include <X11/keysym.h>
#define GL_GLEXT_PROTOTYPES 1
#include <GL/gl.h>
#include <GL/glext.h>
#include <GL/glx.h>
#include <libgen.h>
#include <limits.h>

/* Embedded source dependencies: only the decoders used by VRM textures and
 * MJPEG camera frames are compiled.  No file I/O or image writer is needed. */
#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_PNG
#define STBI_ONLY_JPEG
#define STBI_NO_STDIO
#define STBI_NO_LINEAR
#define STBI_NO_HDR
/* ---- embedded stb_image: PNG/JPEG decoder only ---- */
/* stb_image - v2.34 - public domain image loader - http://nothings.org/stb
                                  no warranty implied; use at your own risk

   == SECURITY NOTE ==

   If security is a priority, consider using Wuffs instead:
     https://github.com/google/wuffs-mirror-release-c
   v0.3 is the current stable version, but v0.4 includes an stb_image-compatible
   API using #define WUFFS_CONFIG__ENABLE_DROP_IN_REPLACEMENT__STB

   Limitations:
     - Wuffs is not public domain, but is available under MIT and Apache licenses.
     - Wuffs supports a different set of file formats.
     - Wuffs source file 1.8 MB (v0.3) or 3.5 MB (v0.4 as of 2026-11-01),
       whereas stb_image is about 0.3 MB.

   == stb_image ==

   Do this:
      #define STB_IMAGE_IMPLEMENTATION
   before you include this file in *one* C or C++ file to create the implementation.

   // i.e. it should look like this:
   #include ...
   #include ...
   #include ...
   #define STB_IMAGE_IMPLEMENTATION
   #include "stb_image.h"

   You can #define STBI_ASSERT(x) before the #include to avoid using assert.h.
   And #define STBI_MALLOC, STBI_REALLOC, and STBI_FREE to avoid using malloc,realloc,free

   STBI_REALLOC_SIZED is an alternative to STBI_REALLOC that is also passed the previously
   alocated size, which can be helpful in certain constrained environments.

   QUICK NOTES:
      Primarily of interest to game developers and other people who can
          avoid problematic images and only need the trivial interface

      JPEG baseline & progressive (12 bpc/arithmetic not supported, same as stock IJG lib)
      PNG 1/2/4/8/16-bit-per-channel

      TGA (not sure what subset, if a subset)
      BMP non-1bpp, non-RLE
      PSD (composited view only, no extra channels, 8/16 bit-per-channel)

      GIF (*comp always reports as 4-channel)
      HDR (radiance rgbE format)
      PNM (PPM and PGM binary only)

      Animated GIF still needs a proper API, but here's one way to do it:
          http://gist.github.com/urraka/685d9a6340b26b830d49

      - decode from memory or through FILE (define STBI_NO_STDIO to remove code)
      - decode from arbitrary I/O callbacks
      - SIMD acceleration on x86/x64 (SSE2) and ARM (NEON)

   Full documentation under "DOCUMENTATION" below.


LICENSE

  See end of file for license information.

RECENT REVISION HISTORY:

      2.34  (2026-11-19) bugfix newly introduced bug
      2.33  (2026-11-19) bugfixes
      2.32  (2026-11-12) fix req_comp regression; other fixes
      2.31  (2026-11-08) many bugfixes and etc.
      2.30  (2024-05-31) avoid erroneous gcc warning
      2.29  (2023-05-xx) optimizations
      2.28  (2023-01-29) many error fixes, security errors, just tons of stuff
      2.27  (2021-07-11) document stbi_info better, 16-bit PNM support, bug fixes
      2.26  (2020-07-13) many minor fixes
      2.25  (2020-02-02) fix warnings
      2.24  (2020-02-02) fix warnings; thread-local failure_reason and flip_vertically

   See end of file for full revision history.


 ============================    Contributors    =========================

 Image formats                          Extensions, features
    Sean Barrett (jpeg, png, bmp)          Jetro Lauha (stbi_info)
    Nicolas Schulz (hdr, psd)              Martin "SpartanJ" Golini (stbi_info)
    Jonathan Dummer (tga)                  James "moose2000" Brown (iPhone PNG)
    Jean-Marc Lienher (gif)                Ben "Disch" Wenger (io callbacks)
    Tom Seddon (pic)                       Omar Cornut (1/2/4-bit PNG)
    Thatcher Ulrich (psd)                  Nicolas Guillemot (vertical flip)
    Ken Miller (pgm, ppm)                  Richard Mitton (16-bit PSD)
    github:urraka (animated gif)           Junggon Kim (PNM comments)
    Christopher Forseth (animated gif)     Daniel Gibson (16-bit TGA)
                                           socks-the-fox (16-bit PNG)
                                           Jeremy Sawicki (handle all ImageNet JPGs)
 Optimizations & bugfixes                  Mikhail Morozov (1-bit BMP)
    Fabian "ryg" Giesen                    Anael Seghezzi (is-16-bit query)
    Arseny Kapoulkine                      Simon Breuss (16-bit PNM)
    John-Mark Allen                        hikari_no_yume (stbi_info2, is_iphone_png)
    Carmelo J Fdez-Aguera

 Bug & warning fixes
    Marc LeBlanc            David Woo          Guillaume George     Martins Mozeiko
    Christpher Lloyd        Jerry Jansson      Joseph Thomson       Blazej Dariusz Roszkowski
    Phil Jordan                                Dave Moore           Roy Eltham
    Hayaki Saito            Nathan Reed        Won Chun
    Luke Graham             Johan Duparc       Nick Verigakis       the Horde3D community
    Thomas Ruf              Ronny Chevalier                         github:rlyeh
    Janez Zemva             John Bartholomew   Michal Cichon        github:romigrou
    Jonathan Blow           Ken Hamada         Tero Hanninen        github:svdijk
    Eugene Golushkov        Laurent Gomila     Cort Stratton        github:snagar
    Aruelien Pocheville     Sergio Gonzalez    Thibault Reuille     github:Zelex
    Cass Everitt            Ryamond Barbiero                        github:grim210
    Paul Du Bois            Engin Manap        Aldo Culquicondor    github:sammyhw
    Philipp Wiesemann       Dale Weiler        Oriol Ferrer Mesia   github:phprus
    Josh Tobin              Neil Bickford      Matthew Gregan       github:poppolopoppo
    Julian Raschke          Gregory Mullen     Christian Floisand   github:darealshinji
    Baldur Karlsson         Kevin Schmidt      JR Smith             github:Michaelangel007
                            Brad Weinberger    Matvey Cherevko      github:mosra
    Luca Sas                Alexander Veselov  Zack Middleton       [reserved]
    Ryan C. Gordon          [reserved]                              [reserved]
                     DO NOT ADD YOUR NAME HERE

                     Jacko Dirks

  To add your name to the credits, pick a random blank space in the middle and fill it.
  80% of merge conflicts on stb PRs are due to people adding their name at the end
  of the credits.
*/

#ifndef STBI_INCLUDE_STB_IMAGE_H
#define STBI_INCLUDE_STB_IMAGE_H

// DOCUMENTATION
//
// Limitations:
//    - no 12-bit-per-channel JPEG
//    - no JPEGs with arithmetic coding
//    - GIF always returns *comp=4
//
// Basic usage (see HDR discussion below for HDR usage):
//    int x,y,n;
//    unsigned char *data = stbi_load(filename, &x, &y, &n, 0);
//    // ... process data if not NULL ...
//    // ... x = width, y = height, n = # 8-bit components per pixel ...
//    // ... replace '0' with '1'..'4' to force that many components per pixel
//    // ... but 'n' will always be the number that it would have been if you said 0
//    stbi_image_free(data);
//
// Standard parameters:
//    int *x                 -- outputs image width in pixels
//    int *y                 -- outputs image height in pixels
//    int *channels_in_file  -- outputs # of image components in image file
//    int desired_channels   -- if non-zero, # of image components requested in result
//
// The return value from an image loader is an 'unsigned char *' which points
// to the pixel data, or NULL on an allocation failure or if the image is
// corrupt or invalid. The pixel data consists of *y scanlines of *x pixels,
// with each pixel consisting of N interleaved 8-bit components; the first
// pixel pointed to is top-left-most in the image. There is no padding between
// image scanlines or between pixels, regardless of format. The number of
// components N is 'desired_channels' if desired_channels is non-zero, or
// *channels_in_file otherwise. If desired_channels is non-zero,
// *channels_in_file has the number of components that _would_ have been
// output otherwise. E.g. if you set desired_channels to 4, you will always
// get RGBA output, but you can check *channels_in_file to see if it's trivially
// opaque because e.g. there were only 3 channels in the source image.
//
// An output image with N components has the following components interleaved
// in this order in each pixel:
//
//     N=#comp     components
//       1           grey
//       2           grey, alpha
//       3           red, green, blue
//       4           red, green, blue, alpha
//
// If image loading fails for any reason, the return value will be NULL,
// and *x, *y, *channels_in_file will be unchanged. The function
// stbi_failure_reason() can be queried for an extremely brief, end-user
// unfriendly explanation of why the load failed. Define STBI_NO_FAILURE_STRINGS
// to avoid compiling these strings at all, and STBI_FAILURE_USERMSG to get slightly
// more user-friendly ones.
//
// Paletted PNG, BMP, GIF, and PIC images are automatically depalettized.
//
// To query the width, height and component count of an image without having to
// decode the full file, you can use the stbi_info family of functions:
//
//   int x,y,n,ok;
//   ok = stbi_info(filename, &x, &y, &n);
//   // returns ok=1 and sets x, y, n if image is a supported format,
//   // 0 otherwise.
//
// The stbi_info2 family provides the same information in struct format, plus
// some additional flags.
//
// Note that stb_image pervasively uses ints in its public API for sizes,
// including sizes of memory buffers. This is now part of the API and thus
// hard to change without causing breakage. As a result, the various image
// loaders all have certain limits on image size; these differ somewhat
// by format but generally boil down to either just under 2GB or just under
// 1GB. When the decoded image would be larger than this, stb_image decoding
// will fail.
//
// Additionally, stb_image will reject image files that have any of their
// dimensions set to a larger value than the configurable STBI_MAX_DIMENSIONS,
// which defaults to 2**24 = 16777216 pixels. Due to the above memory limit,
// the only way to have an image with such dimensions load correctly
// is for it to have a rather extreme aspect ratio. Either way, the
// assumption here is that such larger images are likely to be malformed
// or malicious. If you do need to load an image with individual dimensions
// larger than that, and it still fits in the overall size limit, you can
// #define STBI_MAX_DIMENSIONS on your own to be something larger.
//
// ===========================================================================
//
// UNICODE:
//
//   If compiling for Windows and you wish to use Unicode filenames, compile
//   with
//       #define STBI_WINDOWS_UTF8
//   and pass utf8-encoded filenames. Call stbi_convert_wchar_to_utf8 to convert
//   Windows wchar_t filenames to utf8.
//
// ===========================================================================
//
// Philosophy
//
// stb libraries are designed with the following priorities:
//
//    1. easy to use
//    2. easy to maintain
//    3. good performance
//
// Sometimes I let "good performance" creep up in priority over "easy to maintain",
// and for best performance I may provide less-easy-to-use APIs that give higher
// performance, in addition to the easy-to-use ones. Nevertheless, it's important
// to keep in mind that from the standpoint of you, a client of this library,
// all you care about is #1 and #3, and stb libraries DO NOT emphasize #3 above all.
//
// Some secondary priorities arise directly from the first two, some of which
// provide more explicit reasons why performance can't be emphasized.
//
//    - Portable ("ease of use")
//    - Small source code footprint ("easy to maintain")
//    - No dependencies ("ease of use")
//
// ===========================================================================
//
// I/O callbacks
//
// I/O callbacks allow you to read from arbitrary sources, like packaged
// files or some other source. Data read from callbacks are processed
// through a small internal buffer (currently 128 bytes) to try to reduce
// overhead.
//
// The three functions you must define are "read" (reads some bytes of data),
// "skip" (skips some bytes of data), "eof" (reports if the stream is at the end).
//
// ===========================================================================
//
// SIMD support
//
// The JPEG decoder will try to automatically use SIMD kernels on x86 when
// supported by the compiler. For ARM Neon support, you must explicitly
// request it.
//
// (The old do-it-yourself SIMD API is no longer supported in the current
// code.)
//
// On x86, SSE2 will automatically be used when available based on a run-time
// test; if not, the generic C versions are used as a fall-back. On ARM targets,
// the typical path is to have separate builds for NEON and non-NEON devices
// (at least this is true for iOS and Android). Therefore, the NEON support is
// toggled by a build flag: define STBI_NEON to get NEON loops.
//
// If for some reason you do not want to use any of SIMD code, or if
// you have issues compiling it, you can disable it entirely by
// defining STBI_NO_SIMD.
//
// On 32-bit MinGW, SSE2 support is disabled by default. You can allow it
// by defining STBI_MINGW_ENABLE_SSE2, but this comes with caveats due to
// compiler ABI issues. Search for STBI_MINGW_ENABLE_SSE2 further down in this
// file for details.
//
// ===========================================================================
//
// HDR image support   (disable by defining STBI_NO_HDR)
//
// stb_image supports loading HDR images in general, and currently the Radiance
// .HDR file format specifically. You can still load any file through the existing
// interface; if you attempt to load an HDR file, it will be automatically remapped
// to LDR, assuming gamma 2.2 and an arbitrary scale factor defaulting to 1;
// both of these constants can be reconfigured through this interface:
//
//     stbi_hdr_to_ldr_gamma(2.2f);
//     stbi_hdr_to_ldr_scale(1.0f);
//
// (note, do not use _inverse_ constants; stbi_image will invert them
// appropriately).
//
// Additionally, there is a new, parallel interface for loading files as
// (linear) floats to preserve the full dynamic range:
//
//    float *data = stbi_loadf(filename, &x, &y, &n, 0);
//
// If you load LDR images through this interface, those images will
// be promoted to floating point values, run through the inverse of
// constants corresponding to the above:
//
//     stbi_ldr_to_hdr_scale(1.0f);
//     stbi_ldr_to_hdr_gamma(2.2f);
//
// Finally, given a filename (or an open file or memory block--see header
// file for details) containing image data, you can query for the "most
// appropriate" interface to use (that is, whether the image is HDR or
// not), using:
//
//     stbi_is_hdr(char *filename);
//
// If you also want to query other image details at the same time:
//
//     stbi_info_res r = stbi_info2(filename);
//     if (r.type != STBI_type_unknown && r.is_hdr) {
//        // ...
//     }
//
// ===========================================================================
//
// iPhone PNG support:
//
// iPhone-formatted PNGs, also known as CgBI PNGs, are supported. Unlike
// standard PNGs, these store colors in BGR/BGRA order with premultiplied alpha.
//
// By default, stb_image will load the colors in the same format they were
// stored in. If you need to know which kind of PNG was loaded, and thus the
// color format, call one of the stbi_info2 functions and check is_iphone_png.
//
// Alternatively, if you want stb_image to convert the color order to RGB/RGBA,
// call stbi_convert_iphone_png_to_rgb(1).
//
// Call stbi_set_unpremultiply_on_load(1) as well to force a divide per pixel
// pixel to remove any premultiplied alpha. Note that this currently only works
// when color order conversion is also in use.
//
// ===========================================================================
//
// ADDITIONAL CONFIGURATION
//
//  - You can #define STB_IMAGE_STATIC to cause all STB image functions to
//    get declared with static linkage. This is useful when you want to
//    write an image loader wrapper without the STB functions leaking into
//    the global namespace, or when a project contains (for whatever reason)
//    multiple versions of stb_image.
//
//  - You can suppress implementation of any of the decoders to reduce
//    your code footprint by #defining one or more of the following
//    symbols before creating the implementation.
//
//        STBI_NO_JPEG
//        STBI_NO_PNG
//        STBI_NO_BMP
//        STBI_NO_PSD
//        STBI_NO_TGA
//        STBI_NO_GIF
//        STBI_NO_HDR
//        STBI_NO_PNM   (.ppm and .pgm)
//
//  - You can request *only* certain decoders and suppress all other ones
//    (this will be more forward-compatible, as addition of new decoders
//    doesn't require you to disable them explicitly):
//
//        STBI_ONLY_JPEG
//        STBI_ONLY_PNG
//        STBI_ONLY_BMP
//        STBI_ONLY_PSD
//        STBI_ONLY_TGA
//        STBI_ONLY_GIF
//        STBI_ONLY_HDR
//        STBI_ONLY_PNM   (.ppm and .pgm)
//
//  - Setting STBI_NO_LINEAR will remove the stbi_loadf family of functions
//    that returns pixel data as floats.
//
//  - If you use STBI_NO_PNG (or _ONLY_ without PNG), and you still
//    want the zlib decoder to be available, #define STBI_SUPPORT_ZLIB
//
//  - If you define STBI_MAX_DIMENSIONS, stb_image will reject images greater
//    than that size (in either width or height) without further processing.
//    This is to let programs in the wild set an upper bound to prevent
//    denial-of-service attacks on untrusted data, as one could generate a
//    valid image of gigantic dimensions and force stb_image to allocate a
//    huge block of memory and spend disproportionate time decoding it. By
//    default this is set to (1 << 24), which is 16777216, but that's still
//    very big.

#ifndef STBI_NO_STDIO
#include <stdio.h>
#endif // STBI_NO_STDIO

#define STBI_VERSION 1

enum
{
   STBI_default = 0, // only used for desired_channels

   STBI_grey       = 1,
   STBI_grey_alpha = 2,
   STBI_rgb        = 3,
   STBI_rgb_alpha  = 4
};

enum
{
   STBI_type_unsupported = 0, // image type

   STBI_type_jpeg,
   STBI_type_png,
   STBI_type_gif,
   STBI_type_bmp,
   STBI_type_psd,
   STBI_type_pnm,
   STBI_type_hdr,
   STBI_type_tga,
};

#include <stdlib.h>
typedef unsigned char stbi_uc;
typedef unsigned short stbi_us;

#ifdef __cplusplus
extern "C" {
#endif

#ifndef STBIDEF
#ifdef STB_IMAGE_STATIC
#define STBIDEF static
#else
#define STBIDEF extern
#endif
#endif

//////////////////////////////////////////////////////////////////////////////
//
// PRIMARY API - works on images of any type
//

//
// load image by filename, open file, or memory buffer
//

typedef struct
{
   int      (*read)  (void *user,char *data,int size);   // fill 'data' with 'size' bytes.  return number of bytes actually read
   void     (*skip)  (void *user,int n);                 // skip the next 'n' bytes, or 'unget' the last -n bytes if negative
   int      (*eof)   (void *user);                       // returns nonzero if we are at end of file/data
} stbi_io_callbacks;

////////////////////////////////////
//
// 8-bits-per-channel interface
//

STBIDEF stbi_uc *stbi_load_from_memory   (stbi_uc           const *buffer, int len   , int *x, int *y, int *channels_in_file, int desired_channels);
STBIDEF stbi_uc *stbi_load_from_callbacks(stbi_io_callbacks const *clbk  , void *user, int *x, int *y, int *channels_in_file, int desired_channels);

#ifndef STBI_NO_STDIO
STBIDEF stbi_uc *stbi_load            (char const *filename, int *x, int *y, int *channels_in_file, int desired_channels);
STBIDEF stbi_uc *stbi_load_from_file  (FILE *f, int *x, int *y, int *channels_in_file, int desired_channels);
// for stbi_load_from_file, file pointer is left pointing immediately after image
#endif

#ifndef STBI_NO_GIF
STBIDEF stbi_uc *stbi_load_gif_from_memory(stbi_uc const *buffer, int len, int **delays, int *x, int *y, int *z, int *comp, int req_comp);
#endif

#ifdef STBI_WINDOWS_UTF8
STBIDEF int stbi_convert_wchar_to_utf8(char *buffer, size_t bufferlen, const wchar_t* input);
#endif

////////////////////////////////////
//
// 16-bits-per-channel interface
//

STBIDEF stbi_us *stbi_load_16_from_memory   (stbi_uc const *buffer, int len, int *x, int *y, int *channels_in_file, int desired_channels);
STBIDEF stbi_us *stbi_load_16_from_callbacks(stbi_io_callbacks const *clbk, void *user, int *x, int *y, int *channels_in_file, int desired_channels);

#ifndef STBI_NO_STDIO
STBIDEF stbi_us *stbi_load_16          (char const *filename, int *x, int *y, int *channels_in_file, int desired_channels);
STBIDEF stbi_us *stbi_load_from_file_16(FILE *f, int *x, int *y, int *channels_in_file, int desired_channels);
#endif

////////////////////////////////////
//
// float-per-channel interface
//
#ifndef STBI_NO_LINEAR
   STBIDEF float *stbi_loadf_from_memory     (stbi_uc const *buffer, int len, int *x, int *y, int *channels_in_file, int desired_channels);
   STBIDEF float *stbi_loadf_from_callbacks  (stbi_io_callbacks const *clbk, void *user, int *x, int *y,  int *channels_in_file, int desired_channels);

   #ifndef STBI_NO_STDIO
   STBIDEF float *stbi_loadf            (char const *filename, int *x, int *y, int *channels_in_file, int desired_channels);
   STBIDEF float *stbi_loadf_from_file  (FILE *f, int *x, int *y, int *channels_in_file, int desired_channels);
   #endif
#endif

#ifndef STBI_NO_HDR
   STBIDEF void   stbi_hdr_to_ldr_gamma(float gamma);
   STBIDEF void   stbi_hdr_to_ldr_scale(float scale);
#endif // STBI_NO_HDR

#ifndef STBI_NO_LINEAR
   STBIDEF void   stbi_ldr_to_hdr_gamma(float gamma);
   STBIDEF void   stbi_ldr_to_hdr_scale(float scale);
#endif // STBI_NO_LINEAR

// stbi_is_hdr is always defined, but always returns false if STBI_NO_HDR
STBIDEF int    stbi_is_hdr_from_callbacks(stbi_io_callbacks const *clbk, void *user);
STBIDEF int    stbi_is_hdr_from_memory(stbi_uc const *buffer, int len);
#ifndef STBI_NO_STDIO
STBIDEF int      stbi_is_hdr          (char const *filename);
STBIDEF int      stbi_is_hdr_from_file(FILE *f);
#endif // STBI_NO_STDIO


// get a VERY brief reason for failure
// on most compilers (and ALL modern mainstream compilers) this is threadsafe
STBIDEF const char *stbi_failure_reason  (void);

// free the loaded image -- this is just free()
STBIDEF void     stbi_image_free      (void *retval_from_stbi_load);

// get image dimensions, components, etc without fully decoding (new api)
typedef struct
{
   int type; // STBI_type_*; if this is STBI_type_unsupported (0), the other fields are meaningless

   int x;
   int y;
   int comp;

   int is_16_bit;
   int is_hdr;
   int is_iphone_png;
} stbi_info_res;

STBIDEF stbi_info_res stbi_info2_from_memory(stbi_uc const *buffer, int len);
STBIDEF stbi_info_res stbi_info2_from_callbacks(stbi_io_callbacks const *clbk, void *user);

#ifndef STBI_NO_STDIO
STBIDEF stbi_info_res stbi_info2          (char const *filename);
STBIDEF stbi_info_res stbi_info2_from_file(FILE *f);
#endif

// get image dimensions & components without fully decoding (old api)
STBIDEF int      stbi_info_from_memory(stbi_uc const *buffer, int len, int *x, int *y, int *comp);
STBIDEF int      stbi_info_from_callbacks(stbi_io_callbacks const *clbk, void *user, int *x, int *y, int *comp);
STBIDEF int      stbi_is_16_bit_from_memory(stbi_uc const *buffer, int len);
STBIDEF int      stbi_is_16_bit_from_callbacks(stbi_io_callbacks const *clbk, void *user);

#ifndef STBI_NO_STDIO
STBIDEF int      stbi_info               (char const *filename,     int *x, int *y, int *comp);
STBIDEF int      stbi_info_from_file     (FILE *f,                  int *x, int *y, int *comp);
STBIDEF int      stbi_is_16_bit          (char const *filename);
STBIDEF int      stbi_is_16_bit_from_file(FILE *f);
#endif



// for image formats that explicitly notate that they have premultiplied alpha,
// we just return the colors as stored in the file. set this flag to force
// unpremultiplication. results are undefined if the unpremultiply overflow.
STBIDEF void stbi_set_unpremultiply_on_load(int flag_true_if_should_unpremultiply);

// indicate whether we should process iphone images back to canonical format,
// or just pass them through "as-is"
STBIDEF void stbi_convert_iphone_png_to_rgb(int flag_true_if_should_convert);

// flip the image vertically, so the first pixel in the output array is the bottom left
STBIDEF void stbi_set_flip_vertically_on_load(int flag_true_if_should_flip);

// as above, but only applies to images loaded on the thread that calls the function
// this function is only available if your compiler supports thread-local variables;
// calling it will fail to link if your compiler doesn't
STBIDEF void stbi_set_unpremultiply_on_load_thread(int flag_true_if_should_unpremultiply);
STBIDEF void stbi_convert_iphone_png_to_rgb_thread(int flag_true_if_should_convert);
STBIDEF void stbi_set_flip_vertically_on_load_thread(int flag_true_if_should_flip);

// ZLIB client - used by PNG, available for other purposes

STBIDEF char *stbi_zlib_decode_malloc_guesssize(const char *buffer, int len, int initial_size, int *outlen);
STBIDEF char *stbi_zlib_decode_malloc_guesssize_headerflag(const char *buffer, int len, int initial_size, int *outlen, int parse_header);
STBIDEF char *stbi_zlib_decode_malloc(const char *buffer, int len, int *outlen);
STBIDEF int   stbi_zlib_decode_buffer(char *obuffer, int olen, const char *ibuffer, int ilen);

STBIDEF char *stbi_zlib_decode_noheader_malloc(const char *buffer, int len, int *outlen);
STBIDEF int   stbi_zlib_decode_noheader_buffer(char *obuffer, int olen, const char *ibuffer, int ilen);


#ifdef __cplusplus
}
#endif

//
//
////   end header file   /////////////////////////////////////////////////////
#endif // STBI_INCLUDE_STB_IMAGE_H

#ifdef STB_IMAGE_IMPLEMENTATION

#if defined(STBI_ONLY_JPEG) || defined(STBI_ONLY_PNG) || defined(STBI_ONLY_BMP) \
  || defined(STBI_ONLY_TGA) || defined(STBI_ONLY_GIF) || defined(STBI_ONLY_PSD) \
  || defined(STBI_ONLY_HDR) || defined(STBI_ONLY_PNM) || defined(STBI_ONLY_ZLIB)
   #ifndef STBI_ONLY_JPEG
   #define STBI_NO_JPEG
   #endif
   #ifndef STBI_ONLY_PNG
   #define STBI_NO_PNG
   #endif
   #ifndef STBI_ONLY_BMP
   #define STBI_NO_BMP
   #endif
   #ifndef STBI_ONLY_PSD
   #define STBI_NO_PSD
   #endif
   #ifndef STBI_ONLY_TGA
   #define STBI_NO_TGA
   #endif
   #ifndef STBI_ONLY_GIF
   #define STBI_NO_GIF
   #endif
   #ifndef STBI_ONLY_HDR
   #define STBI_NO_HDR
   #endif
   #ifndef STBI_ONLY_PNM
   #define STBI_NO_PNM
   #endif
#endif

#if defined(STBI_NO_PNG) && !defined(STBI_SUPPORT_ZLIB) && !defined(STBI_NO_ZLIB)
#define STBI_NO_ZLIB
#endif


#include <stdarg.h>
#include <stddef.h> // ptrdiff_t on osx
#include <stdlib.h>
#include <string.h>
#include <limits.h>

#if !defined(STBI_NO_LINEAR) || !defined(STBI_NO_HDR)
#include <math.h>  // ldexp, pow
#endif

#ifndef STBI_NO_STDIO
#include <stdio.h>
#endif

#ifndef STBI_ASSERT
#include <assert.h>
#define STBI_ASSERT(x) assert(x)
#endif

#ifdef __cplusplus
#define STBI_EXTERN extern "C"
#else
#define STBI_EXTERN extern
#endif


#ifndef _MSC_VER
   #ifdef __cplusplus
   #define stbi_inline inline
   #else
   #define stbi_inline
   #endif
#else
   #define stbi_inline __forceinline
#endif

#ifndef STBI_NO_THREAD_LOCALS
   #if defined(__cplusplus) &&  __cplusplus >= 201103L
      #define STBI_THREAD_LOCAL       thread_local
   #elif defined(__GNUC__) && __GNUC__ < 5
      #define STBI_THREAD_LOCAL       __thread
   #elif defined(_MSC_VER)
      #define STBI_THREAD_LOCAL       __declspec(thread)
   #elif defined (__STDC_VERSION__) && __STDC_VERSION__ >= 201112L && !defined(__STDC_NO_THREADS__)
      #define STBI_THREAD_LOCAL       _Thread_local
   #endif

   #ifndef STBI_THREAD_LOCAL
      #if defined(__GNUC__)
        #define STBI_THREAD_LOCAL       __thread
      #endif
   #endif
#endif

#if defined(_MSC_VER) || defined(__SYMBIAN32__)
typedef unsigned short stbi__uint16;
typedef   signed short stbi__int16;
typedef unsigned int   stbi__uint32;
typedef   signed int   stbi__int32;
#else
#include <stdint.h>
typedef uint16_t stbi__uint16;
typedef int16_t  stbi__int16;
typedef uint32_t stbi__uint32;
typedef int32_t  stbi__int32;
#endif

// should produce compiler error if size is wrong
typedef unsigned char validate_uint32[sizeof(stbi__uint32)==4 ? 1 : -1];

#ifdef _MSC_VER
#define STBI_NOTUSED(v)  (void)(v)
#else
#define STBI_NOTUSED(v)  (void)sizeof(v)
#endif

#ifdef _MSC_VER
   #define stbi_lrot(x,y)  _lrotl(x,y)
#else
   #define stbi_lrot(x,y)  (((x) << (y)) | ((x) >> (-(y) & 31)))
#endif

#if defined(STBI_MALLOC) && defined(STBI_FREE) && (defined(STBI_REALLOC) || defined(STBI_REALLOC_SIZED))
// ok
#elif !defined(STBI_MALLOC) && !defined(STBI_FREE) && !defined(STBI_REALLOC) && !defined(STBI_REALLOC_SIZED)
// ok
#else
#error "Must define all or none of STBI_MALLOC, STBI_FREE, and STBI_REALLOC (or STBI_REALLOC_SIZED)."
#endif

#ifndef STBI_MALLOC
#define STBI_MALLOC(sz)           malloc(sz)
#define STBI_REALLOC(p,newsz)     realloc(p,newsz)
#define STBI_FREE(p)              free(p)
#endif

#ifndef STBI_REALLOC_SIZED
#define STBI_REALLOC_SIZED(p,oldsz,newsz) STBI_REALLOC(p,newsz)
#endif

// x86/x64 detection
#if (defined(__x86_64__) || defined(_M_X64)) && !defined(_M_ARM64EC)
#define STBI__X64_TARGET
#elif defined(__i386) || defined(_M_IX86)
#define STBI__X86_TARGET
#endif

#if defined(__GNUC__) && defined(STBI__X86_TARGET) && !defined(__SSE2__) && !defined(STBI_NO_SIMD)
// gcc doesn't support sse2 intrinsics unless you compile with -msse2,
// which in turn means it gets to use SSE2 everywhere. This is unfortunate,
// but previous attempts to provide the SSE2 functions with runtime
// detection caused numerous issues. The way architecture extensions are
// exposed in GCC/Clang is, sadly, not really suited for one-file libs.
// New behavior: if compiled with -msse2, we use SSE2 without any
// detection; if not, we don't use it at all.
#define STBI_NO_SIMD
#endif

#if defined(__MINGW32__) && defined(STBI__X86_TARGET) && !defined(STBI_MINGW_ENABLE_SSE2) && !defined(STBI_NO_SIMD)
// Note that __MINGW32__ doesn't actually mean 32-bit, so we have to avoid STBI__X64_TARGET
//
// 32-bit MinGW wants ESP to be 16-byte aligned, but this is not in the
// Windows ABI and VC++ as well as Windows DLLs don't maintain that invariant.
// As a result, enabling SSE2 on 32-bit MinGW is dangerous when not
// simultaneously enabling "-mstackrealign".
//
// See https://github.com/nothings/stb/issues/81 for more information.
//
// So default to no SSE2 on 32-bit MinGW. If you've read this far and added
// -mstackrealign to your build settings, feel free to #define STBI_MINGW_ENABLE_SSE2.
#define STBI_NO_SIMD
#endif

#if !defined(STBI_NO_SIMD) && (defined(STBI__X86_TARGET) || defined(STBI__X64_TARGET))
#define STBI__SSE2
#include <emmintrin.h>

#ifdef _MSC_VER

#if _MSC_VER >= 1400  // not VC6
#include <intrin.h> // __cpuid
static int stbi__cpuid3(void)
{
   int info[4];
   __cpuid(info,1);
   return info[3];
}
#else
static int stbi__cpuid3(void)
{
   int res;
   __asm {
      mov  eax,1
      cpuid
      mov  res,edx
   }
   return res;
}
#endif

#define STBI__SIMD_ALIGN(type, name) __declspec(align(16)) type name

#if !defined(STBI_NO_JPEG) && defined(STBI__SSE2)
static int stbi__sse2_available(void)
{
   int info3 = stbi__cpuid3();
   return ((info3 >> 26) & 1) != 0;
}
#endif

#else // assume GCC-style if not VC++
#define STBI__SIMD_ALIGN(type, name) type name __attribute__((aligned(16)))

#if !defined(STBI_NO_JPEG) && defined(STBI__SSE2)
static int stbi__sse2_available(void)
{
   // If we're even attempting to compile this on GCC/Clang, that means
   // -msse2 is on, which means the compiler is allowed to use SSE2
   // instructions at will, and so are we.
   return 1;
}
#endif

#endif
#endif

// 64-bit ARM targets always support AdvSIMD
#if (defined(__aarch64__) || defined(_M_ARM64) || defined(_M_ARM64EC)) && !defined(STBI_NEON)
#define STBI_NEON
#endif

// ARM NEON
#if defined(STBI_NO_SIMD) && defined(STBI_NEON)
#undef STBI_NEON
#endif

#ifdef STBI_NEON
#include <arm_neon.h>
#ifdef _MSC_VER
#define STBI__SIMD_ALIGN(type, name) __declspec(align(16)) type name
#else
#define STBI__SIMD_ALIGN(type, name) type name __attribute__((aligned(16)))
#endif
#endif

#ifndef STBI__SIMD_ALIGN
#define STBI__SIMD_ALIGN(type, name) type name
#endif

#ifndef STBI_MAX_DIMENSIONS
#define STBI_MAX_DIMENSIONS (1 << 24)
#endif

///////////////////////////////////////////////
//
//  stbi__context struct and start_xxx functions

// stbi__context structure is our basic context used by all images, so it
// contains all the IO context, plus some basic image information
typedef struct
{
   stbi__uint32 img_x, img_y;
   int img_n, img_out_n;

   stbi_io_callbacks io;
   void *io_user_data;

   int read_from_callbacks;
   int buflen;
   stbi_uc buffer_start[128];
   int callback_already_read;

   stbi_uc *img_buffer, *img_buffer_end;
   stbi_uc *img_buffer_original, *img_buffer_original_end;
} stbi__context;


static void stbi__refill_buffer(stbi__context *s);

// initialize a memory-decode context
static void stbi__start_mem(stbi__context *s, stbi_uc const *buffer, int len)
{
   s->io.read = NULL;
   s->read_from_callbacks = 0;
   s->callback_already_read = 0;
   s->img_buffer = s->img_buffer_original = (stbi_uc *) buffer;
   s->img_buffer_end = s->img_buffer_original_end = (stbi_uc *) buffer+len;
}

// initialize a callback-based context
static void stbi__start_callbacks(stbi__context *s, stbi_io_callbacks *c, void *user)
{
   s->io = *c;
   s->io_user_data = user;
   s->buflen = sizeof(s->buffer_start);
   s->read_from_callbacks = 1;
   s->callback_already_read = 0;
   s->img_buffer = s->img_buffer_original = s->buffer_start;
   stbi__refill_buffer(s);
   s->img_buffer_original_end = s->img_buffer_end;
}

static void stbi__stop(stbi__context *s)
{
   if (s->img_buffer != s->img_buffer_end && s->io.read && s->io.skip) {
      // there are remaining characters in the IO buffer, skip back to the actual position we finished at
      (s->io.skip)(s->io_user_data, -(int) (s->img_buffer_end - s->img_buffer));
   }
}

#ifndef STBI_NO_STDIO

static int stbi__stdio_read(void *user, char *data, int size)
{
   return (int) fread(data,1,size,(FILE*) user);
}

static void stbi__stdio_skip(void *user, int n)
{
   int ch;
   fseek((FILE*) user, n, SEEK_CUR);
   ch = fgetc((FILE*) user);  /* have to read a byte to reset feof()'s flag */
   if (ch != EOF) {
      ungetc(ch, (FILE *) user);  /* push byte back onto stream if valid. */
   }
}

static int stbi__stdio_eof(void *user)
{
   return feof((FILE*) user) || ferror((FILE *) user);
}

static stbi_io_callbacks stbi__stdio_callbacks =
{
   stbi__stdio_read,
   stbi__stdio_skip,
   stbi__stdio_eof,
};

static void stbi__start_file(stbi__context *s, FILE *f)
{
   stbi__start_callbacks(s, &stbi__stdio_callbacks, (void *) f);
}

#endif // !STBI_NO_STDIO

static void stbi__rewind(stbi__context *s)
{
   // conceptually rewind SHOULD rewind to the beginning of the stream,
   // but we just rewind to the beginning of the initial buffer, because
   // we only use it after doing 'test', which only ever looks at at most 92 bytes
   s->img_buffer = s->img_buffer_original;
   s->img_buffer_end = s->img_buffer_original_end;
}

enum
{
   STBI_ORDER_RGB,
   STBI_ORDER_BGR
};

typedef struct
{
   int bits_per_channel;
   int num_channels;
   int channel_order;
} stbi__result_info;

#ifndef STBI_NO_JPEG
static int      stbi__jpeg_test(stbi__context *s);
static void    *stbi__jpeg_load(stbi__context *s, int *x, int *y, int *comp, int req_comp, stbi__result_info *ri);
static int      stbi__jpeg_info(stbi__context *s, stbi_info_res *res);
#endif

#ifndef STBI_NO_PNG
static int      stbi__png_test(stbi__context *s);
static void    *stbi__png_load(stbi__context *s, int *x, int *y, int *comp, int req_comp, stbi__result_info *ri);
static int      stbi__png_info(stbi__context *s, stbi_info_res *res);
#endif

#ifndef STBI_NO_BMP
static int      stbi__bmp_test(stbi__context *s);
static void    *stbi__bmp_load(stbi__context *s, int *x, int *y, int *comp, int req_comp, stbi__result_info *ri);
static int      stbi__bmp_info(stbi__context *s, stbi_info_res *res);
#endif

#ifndef STBI_NO_TGA
static int      stbi__tga_test(stbi__context *s);
static void    *stbi__tga_load(stbi__context *s, int *x, int *y, int *comp, int req_comp, stbi__result_info *ri);
static int      stbi__tga_info(stbi__context *s, stbi_info_res *res);
#endif

#ifndef STBI_NO_PSD
static int      stbi__psd_test(stbi__context *s);
static void    *stbi__psd_load(stbi__context *s, int *x, int *y, int *comp, int req_comp, stbi__result_info *ri, int bpc);
static int      stbi__psd_info(stbi__context *s, stbi_info_res *res);
#endif

#ifndef STBI_NO_HDR
static int      stbi__hdr_test(stbi__context *s);
static float   *stbi__hdr_load(stbi__context *s, int *x, int *y, int *comp, int req_comp, stbi__result_info *ri);
static int      stbi__hdr_info(stbi__context *s, stbi_info_res *res);
#endif

// PIC support removed Oct 2026. If you really need to load a PIC file, use either an old version of stb_image
// or convert with a tool like ImageMagick.

#ifndef STBI_NO_GIF
static int      stbi__gif_test(stbi__context *s);
static void    *stbi__gif_load(stbi__context *s, int *x, int *y, int *comp, int req_comp, stbi__result_info *ri);
static void    *stbi__load_gif_main(stbi__context *s, int **delays, int *x, int *y, int *z, int *comp, int req_comp);
static int      stbi__gif_info(stbi__context *s, stbi_info_res *res);
#endif

#ifndef STBI_NO_PNM
static int      stbi__pnm_test(stbi__context *s);
static void    *stbi__pnm_load(stbi__context *s, int *x, int *y, int *comp, int req_comp, stbi__result_info *ri);
static int      stbi__pnm_info(stbi__context *s, stbi_info_res *res);
#endif

static
#ifdef STBI_THREAD_LOCAL
STBI_THREAD_LOCAL
#endif
const char *stbi__g_failure_reason;

STBIDEF const char *stbi_failure_reason(void)
{
   return stbi__g_failure_reason;
}

#ifndef STBI_NO_FAILURE_STRINGS
static int stbi__err(const char *str)
{
   stbi__g_failure_reason = str;
   return 0;
}
#endif

static void *stbi__malloc(size_t size)
{
    return STBI_MALLOC(size);
}

// stb_image uses ints pervasively, including for offset calculations.
// therefore the largest decoded image size we can support with the
// current code, even on 64-bit targets, is INT_MAX. this is not a
// significant limitation for the intended use case.
//
// we do, however, need to make sure our size calculations don't
// overflow. hence a few helper functions for size calculations that
// multiply integers together, making sure that they're non-negative
// and no overflow occurs.

// return 1 if the sum is valid, 0 on overflow.
// negative terms are considered invalid.
static int stbi__addsizes_valid(int a, int b)
{
   if (b < 0) return 0;
   // now 0 <= b <= INT_MAX, hence also
   // 0 <= INT_MAX - b <= INTMAX.
   // And "a + b <= INT_MAX" (which might overflow) is the
   // same as a <= INT_MAX - b (no overflow)
   return a <= INT_MAX - b;
}

// returns 1 if the product is valid, 0 on overflow.
// negative factors are considered invalid.
static int stbi__mul2sizes_valid(int a, int b)
{
   if (a < 0 || b < 0) return 0;
   if (b == 0) return 1; // mul-by-0 is always safe
   // portable way to check for no overflows in a*b
   return a <= INT_MAX/b;
}

#if !defined(STBI_NO_JPEG) || !defined(STBI_NO_PNG) || !defined(STBI_NO_TGA) || !defined(STBI_NO_HDR) || !defined(STBI_NO_GIF)
// returns 1 if "a*b + add" has no negative terms/factors and doesn't overflow
static int stbi__mad2sizes_valid(int a, int b, int add)
{
   return stbi__mul2sizes_valid(a, b) && stbi__addsizes_valid(a*b, add);
}
#endif

// returns 1 if "a*b*c + add" has no negative terms/factors and doesn't overflow
static int stbi__mad3sizes_valid(int a, int b, int c, int add)
{
   return stbi__mul2sizes_valid(a, b) && stbi__mul2sizes_valid(a*b, c) &&
      stbi__addsizes_valid(a*b*c, add);
}

// returns 1 if "a*b*c*d + add" has no negative terms/factors and doesn't overflow
static int stbi__mad4sizes_valid(int a, int b, int c, int d, int add)
{
   return stbi__mul2sizes_valid(a, b) && stbi__mul2sizes_valid(a*b, c) &&
      stbi__mul2sizes_valid(a*b*c, d) && stbi__addsizes_valid(a*b*c*d, add);
}

#if !defined(STBI_NO_JPEG) || !defined(STBI_NO_PNG) || !defined(STBI_NO_TGA) || !defined(STBI_NO_HDR) || !defined(STBI_NO_GIF)
// mallocs with size overflow checking
static void *stbi__malloc_mad2(int a, int b, int add)
{
   if (!stbi__mad2sizes_valid(a, b, add)) return NULL;
   return stbi__malloc(a*b + add);
}
#endif

static void *stbi__malloc_mad3(int a, int b, int c, int add)
{
   if (!stbi__mad3sizes_valid(a, b, c, add)) return NULL;
   return stbi__malloc(a*b*c + add);
}

#if !defined(STBI_NO_LINEAR) || !defined(STBI_NO_HDR) || !defined(STBI_NO_PNM) || !defined(STBI_NO_PNG) || !defined(STBI_NO_PSD)
static void *stbi__malloc_mad4(int a, int b, int c, int d, int add)
{
   if (!stbi__mad4sizes_valid(a, b, c, d, add)) return NULL;
   return stbi__malloc(a*b*c*d + add);
}
#endif

#if !defined(STBI_NO_JPEG) || !defined(STBI_NO_GIF)
// returns 1 if the sum of two signed ints is valid (between -2^31 and 2^31-1 inclusive), 0 on overflow.
static int stbi__addints_valid(int a, int b)
{
   if ((a >= 0) != (b >= 0)) return 1; // a and b have different signs, so no overflow
   if (a < 0 && b < 0) return a >= INT_MIN - b; // same as a + b >= INT_MIN; INT_MIN - b cannot overflow since b < 0.
   return a <= INT_MAX - b;
}
#endif

#if !defined(STBI_NO_JPEG)
// returns 1 if the product of two ints fits in a signed short, 0 on overflow.
static int stbi__mul2shorts_valid(int a, int b)
{
   if (b == 0 || b == -1) return 1; // multiplication by 0 is always 0; check for -1 so SHRT_MIN/b doesn't overflow
   if ((a >= 0) == (b >= 0)) return a <= SHRT_MAX/b; // product is positive, so similar to mul2sizes_valid
   if (b < 0) return a <= SHRT_MIN / b; // same as a * b >= SHRT_MIN
   return a >= SHRT_MIN / b;
}
#endif

// stbi__err - error
// stbi__errpf - error returning pointer to float
// stbi__errpuc - error returning pointer to unsigned char

#ifdef STBI_NO_FAILURE_STRINGS
   #define stbi__err(x,y)  0
#elif defined(STBI_FAILURE_USERMSG)
   #define stbi__err(x,y)  stbi__err(y)
#else
   #define stbi__err(x,y)  stbi__err(x)
#endif

#define stbi__errpf(x,y)   ((float *)(size_t) (stbi__err(x,y)?NULL:NULL))
#define stbi__errpuc(x,y)  ((unsigned char *)(size_t) (stbi__err(x,y)?NULL:NULL))

STBIDEF void stbi_image_free(void *retval_from_stbi_load)
{
   STBI_FREE(retval_from_stbi_load);
}

#ifndef STBI_NO_LINEAR
static float   *stbi__ldr_to_hdr(stbi_uc *data, int x, int y, int comp);
#endif

#ifndef STBI_NO_HDR
static stbi_uc *stbi__hdr_to_ldr(float   *data, int x, int y, int comp);
#endif

static int stbi__vertically_flip_on_load_global = 0;

STBIDEF void stbi_set_flip_vertically_on_load(int flag_true_if_should_flip)
{
   stbi__vertically_flip_on_load_global = flag_true_if_should_flip;
}

#ifndef STBI_THREAD_LOCAL
#define stbi__vertically_flip_on_load  stbi__vertically_flip_on_load_global
#else
static STBI_THREAD_LOCAL int stbi__vertically_flip_on_load_local, stbi__vertically_flip_on_load_set;

STBIDEF void stbi_set_flip_vertically_on_load_thread(int flag_true_if_should_flip)
{
   stbi__vertically_flip_on_load_local = flag_true_if_should_flip;
   stbi__vertically_flip_on_load_set = 1;
}

#define stbi__vertically_flip_on_load  (stbi__vertically_flip_on_load_set       \
                                         ? stbi__vertically_flip_on_load_local  \
                                         : stbi__vertically_flip_on_load_global)
#endif // STBI_THREAD_LOCAL

static void *stbi__load_main(stbi__context *s, int *x, int *y, int *comp, int req_comp, stbi__result_info *ri, int bpc)
{
   memset(ri, 0, sizeof(*ri)); // make sure it's initialized if we add new fields
   ri->bits_per_channel = 8; // default is 8 so most paths don't have to be changed
   ri->channel_order = STBI_ORDER_RGB; // all current input & output are this, but this is here so we can add BGR order
   ri->num_channels = 0;

   if (req_comp < 0 || req_comp > 4) return stbi__errpuc("bad req_comp", "Invalid value for required components");

   // test the formats with a very explicit header first (at least a FOURCC
   // or distinctive magic number first)
   #ifndef STBI_NO_PNG
   if (stbi__png_test(s))  return stbi__png_load(s,x,y,comp,req_comp, ri);
   #endif
   #ifndef STBI_NO_BMP
   if (stbi__bmp_test(s))  return stbi__bmp_load(s,x,y,comp,req_comp, ri);
   #endif
   #ifndef STBI_NO_GIF
   if (stbi__gif_test(s))  return stbi__gif_load(s,x,y,comp,req_comp, ri);
   #endif
   #ifndef STBI_NO_PSD
   if (stbi__psd_test(s))  return stbi__psd_load(s,x,y,comp,req_comp, ri, bpc);
   #else
   STBI_NOTUSED(bpc);
   #endif

   // then the formats that can end up attempting to load with just 1 or 2
   // bytes matching expectations; these are prone to false positives, so
   // try them later
   #ifndef STBI_NO_JPEG
   if (stbi__jpeg_test(s)) return stbi__jpeg_load(s,x,y,comp,req_comp, ri);
   #endif
   #ifndef STBI_NO_PNM
   if (stbi__pnm_test(s))  return stbi__pnm_load(s,x,y,comp,req_comp, ri);
   #endif

   #ifndef STBI_NO_HDR
   if (stbi__hdr_test(s)) {
      float *hdr = stbi__hdr_load(s, x,y,comp,req_comp, ri);
      return stbi__hdr_to_ldr(hdr, *x, *y, req_comp ? req_comp : *comp);
   }
   #endif

   #ifndef STBI_NO_TGA
   // test tga last because it's a crappy test!
   if (stbi__tga_test(s))
      return stbi__tga_load(s,x,y,comp,req_comp, ri);
   #endif

   return stbi__errpuc("unknown image type", "Image not of any known type, or corrupt");
}

static stbi_uc *stbi__convert_16_to_8(stbi__uint16 *orig, int w, int h, int channels)
{
   int i, img_len;
   stbi_uc *reduced;

   if (!stbi__mad3sizes_valid(w, h, channels, 0)) return stbi__errpuc("too large", "Image too large to convert");

   img_len = w * h * channels;
   reduced = (stbi_uc *) stbi__malloc(img_len);
   if (reduced == NULL) {
       STBI_FREE(orig);
       return stbi__errpuc("outofmem", "Out of memory");
   }

   for (i = 0; i < img_len; ++i)
      reduced[i] = (stbi_uc)((orig[i] >> 8) & 0xFF); // top half of each byte is sufficient approx of 16->8 bit scaling

   STBI_FREE(orig);
   return reduced;
}

static stbi__uint16 *stbi__convert_8_to_16(stbi_uc *orig, int w, int h, int channels)
{
   int i, img_len;
   stbi__uint16 *enlarged;

   if (!stbi__mad4sizes_valid(w, h, channels, 2, 0)) return (stbi__uint16 *) stbi__errpuc("too large", "Image too large to convert");

   img_len = w * h * channels;
   enlarged = (stbi__uint16 *) stbi__malloc(img_len*2);
   if (enlarged == NULL) {
       STBI_FREE(orig);
       return (stbi__uint16 *) stbi__errpuc("outofmem", "Out of memory");
   }

   for (i = 0; i < img_len; ++i)
      enlarged[i] = (stbi__uint16)((orig[i] << 8) + orig[i]); // replicate to high and low byte, maps 0->0, 255->0xffff

   STBI_FREE(orig);
   return enlarged;
}

static void stbi__vertical_flip(void *image, int w, int h, int bytes_per_pixel)
{
   int row;
   size_t bytes_per_row = (size_t)w * bytes_per_pixel;
   stbi_uc temp[2048];
   stbi_uc *bytes = (stbi_uc *)image;

   for (row = 0; row < (h>>1); row++) {
      stbi_uc *row0 = bytes + row*bytes_per_row;
      stbi_uc *row1 = bytes + (h - row - 1)*bytes_per_row;
      // swap row0 with row1
      size_t bytes_left = bytes_per_row;
      while (bytes_left) {
         size_t bytes_copy = (bytes_left < sizeof(temp)) ? bytes_left : sizeof(temp);
         memcpy(temp, row0, bytes_copy);
         memcpy(row0, row1, bytes_copy);
         memcpy(row1, temp, bytes_copy);
         row0 += bytes_copy;
         row1 += bytes_copy;
         bytes_left -= bytes_copy;
      }
   }
}

static unsigned char *stbi__load_and_postprocess_8bit(stbi__context *s, int *x, int *y, int *comp, int req_comp)
{
   stbi__result_info ri;
   void *result = stbi__load_main(s, x, y, comp, req_comp, &ri, 8);

   if (result == NULL)
      return NULL;

   // it is the responsibility of the loaders to make sure we get either 8 or 16 bit.
   STBI_ASSERT(ri.bits_per_channel == 8 || ri.bits_per_channel == 16);

   if (ri.bits_per_channel != 8) {
      result = stbi__convert_16_to_8((stbi__uint16 *) result, *x, *y, req_comp == 0 ? *comp : req_comp);
      ri.bits_per_channel = 8;
   }

   // @TODO: move stbi__convert_format to here

   if (stbi__vertically_flip_on_load) {
      int channels = req_comp ? req_comp : *comp;
      stbi__vertical_flip(result, *x, *y, channels * sizeof(stbi_uc));
   }

   return (unsigned char *) result;
}

static stbi__uint16 *stbi__load_and_postprocess_16bit(stbi__context *s, int *x, int *y, int *comp, int req_comp)
{
   stbi__result_info ri;
   void *result = stbi__load_main(s, x, y, comp, req_comp, &ri, 16);

   if (result == NULL)
      return NULL;

   // it is the responsibility of the loaders to make sure we get either 8 or 16 bit.
   STBI_ASSERT(ri.bits_per_channel == 8 || ri.bits_per_channel == 16);

   if (ri.bits_per_channel != 16) {
      result = stbi__convert_8_to_16((stbi_uc *) result, *x, *y, req_comp == 0 ? *comp : req_comp);
      ri.bits_per_channel = 16;
   }

   // @TODO: move stbi__convert_format16 to here
   // @TODO: special case RGB-to-Y (and RGBA-to-YA) for 8-bit-to-16-bit case to keep more precision

   if (stbi__vertically_flip_on_load) {
      int channels = req_comp ? req_comp : *comp;
      stbi__vertical_flip(result, *x, *y, channels * sizeof(stbi__uint16));
   }

   return (stbi__uint16 *) result;
}

#if !defined(STBI_NO_HDR) && !defined(STBI_NO_LINEAR)
static void stbi__float_postprocess(float *result, int *x, int *y, int *comp, int req_comp)
{
   if (stbi__vertically_flip_on_load && result != NULL) {
      int channels = req_comp ? req_comp : *comp;
      stbi__vertical_flip(result, *x, *y, channels * sizeof(float));
   }
}
#endif

#ifndef STBI_NO_STDIO

#if defined(_WIN32) && defined(STBI_WINDOWS_UTF8)
STBI_EXTERN __declspec(dllimport) int __stdcall MultiByteToWideChar(unsigned int cp, unsigned long flags, const char *str, int cbmb, wchar_t *widestr, int cchwide);
STBI_EXTERN __declspec(dllimport) int __stdcall WideCharToMultiByte(unsigned int cp, unsigned long flags, const wchar_t *widestr, int cchwide, char *str, int cbmb, const char *defchar, int *used_default);
#endif

#if defined(_WIN32) && defined(STBI_WINDOWS_UTF8)
STBIDEF int stbi_convert_wchar_to_utf8(char *buffer, size_t bufferlen, const wchar_t* input)
{
	return WideCharToMultiByte(65001 /* UTF8 */, 0, input, -1, buffer, (int) bufferlen, NULL, NULL);
}
#endif

static FILE *stbi__fopen(char const *filename, char const *mode)
{
   FILE *f;
#if defined(_WIN32) && defined(STBI_WINDOWS_UTF8)
   wchar_t wMode[64];
   wchar_t wFilename[1024];
	if (0 == MultiByteToWideChar(65001 /* UTF8 */, 0, filename, -1, wFilename, sizeof(wFilename)/sizeof(*wFilename)))
      return 0;

	if (0 == MultiByteToWideChar(65001 /* UTF8 */, 0, mode, -1, wMode, sizeof(wMode)/sizeof(*wMode)))
      return 0;

#if defined(_MSC_VER) && _MSC_VER >= 1400
	if (0 != _wfopen_s(&f, wFilename, wMode))
		f = 0;
#else
   f = _wfopen(wFilename, wMode);
#endif

#elif defined(_MSC_VER) && _MSC_VER >= 1400
   if (0 != fopen_s(&f, filename, mode))
      f=0;
#else
   f = fopen(filename, mode);
#endif
   return f;
}


STBIDEF stbi_uc *stbi_load(char const *filename, int *x, int *y, int *comp, int req_comp)
{
   FILE *f = stbi__fopen(filename, "rb");
   unsigned char *result;
   if (!f) return stbi__errpuc("can't fopen", "Unable to open file");
   result = stbi_load_from_file(f,x,y,comp,req_comp);
   fclose(f);
   return result;
}

STBIDEF stbi_uc *stbi_load_from_file(FILE *f, int *x, int *y, int *comp, int req_comp)
{
   unsigned char *result;
   stbi__context s;
   stbi__start_file(&s,f);
   result = stbi__load_and_postprocess_8bit(&s,x,y,comp,req_comp);
   stbi__stop(&s);
   return result;
}

STBIDEF stbi__uint16 *stbi_load_from_file_16(FILE *f, int *x, int *y, int *comp, int req_comp)
{
   stbi__uint16 *result;
   stbi__context s;
   stbi__start_file(&s,f);
   result = stbi__load_and_postprocess_16bit(&s,x,y,comp,req_comp);
   stbi__stop(&s);
   return result;
}

STBIDEF stbi_us *stbi_load_16(char const *filename, int *x, int *y, int *comp, int req_comp)
{
   FILE *f = stbi__fopen(filename, "rb");
   stbi__uint16 *result;
   if (!f) return (stbi_us *) stbi__errpuc("can't fopen", "Unable to open file");
   result = stbi_load_from_file_16(f,x,y,comp,req_comp);
   fclose(f);
   return result;
}


#endif //!STBI_NO_STDIO

STBIDEF stbi_us *stbi_load_16_from_memory(stbi_uc const *buffer, int len, int *x, int *y, int *channels_in_file, int desired_channels)
{
   stbi__context s;
   stbi__start_mem(&s,buffer,len);
   return stbi__load_and_postprocess_16bit(&s,x,y,channels_in_file,desired_channels);
}

STBIDEF stbi_us *stbi_load_16_from_callbacks(stbi_io_callbacks const *clbk, void *user, int *x, int *y, int *channels_in_file, int desired_channels)
{
   stbi_us *result;
   stbi__context s;
   stbi__start_callbacks(&s, (stbi_io_callbacks *)clbk, user);
   result = stbi__load_and_postprocess_16bit(&s,x,y,channels_in_file,desired_channels);
   stbi__stop(&s);
   return result;
}

STBIDEF stbi_uc *stbi_load_from_memory(stbi_uc const *buffer, int len, int *x, int *y, int *comp, int req_comp)
{
   stbi__context s;
   stbi__start_mem(&s,buffer,len);
   return stbi__load_and_postprocess_8bit(&s,x,y,comp,req_comp);
}

STBIDEF stbi_uc *stbi_load_from_callbacks(stbi_io_callbacks const *clbk, void *user, int *x, int *y, int *comp, int req_comp)
{
   stbi_uc *result;
   stbi__context s;
   stbi__start_callbacks(&s, (stbi_io_callbacks *) clbk, user);
   result = stbi__load_and_postprocess_8bit(&s,x,y,comp,req_comp);
   stbi__stop(&s);
   return result;
}

#ifndef STBI_NO_GIF
STBIDEF stbi_uc *stbi_load_gif_from_memory(stbi_uc const *buffer, int len, int **delays, int *x, int *y, int *z, int *comp, int req_comp)
{
   stbi__context s;
   stbi__start_mem(&s,buffer,len);

   if (req_comp < 0 || req_comp > 4)
      return stbi__errpuc("bad req_comp", "Invalid number of required components");

   return (unsigned char*) stbi__load_gif_main(&s, delays, x, y, z, comp, req_comp);
}
#endif

#ifndef STBI_NO_LINEAR
static float *stbi__loadf_main(stbi__context *s, int *x, int *y, int *comp, int req_comp)
{
   unsigned char *data;
   #ifndef STBI_NO_HDR
   if (stbi__hdr_test(s)) {
      stbi__result_info ri;
      float *hdr_data = stbi__hdr_load(s,x,y,comp,req_comp, &ri);
      if (hdr_data)
         stbi__float_postprocess(hdr_data,x,y,comp,req_comp);
      return hdr_data;
   }
   #endif
   data = stbi__load_and_postprocess_8bit(s, x, y, comp, req_comp);
   if (data)
      return stbi__ldr_to_hdr(data, *x, *y, req_comp ? req_comp : *comp);
   return stbi__errpf("unknown image type", "Image not of any known type, or corrupt");
}

STBIDEF float *stbi_loadf_from_memory(stbi_uc const *buffer, int len, int *x, int *y, int *comp, int req_comp)
{
   stbi__context s;
   stbi__start_mem(&s,buffer,len);
   return stbi__loadf_main(&s,x,y,comp,req_comp);
}

STBIDEF float *stbi_loadf_from_callbacks(stbi_io_callbacks const *clbk, void *user, int *x, int *y, int *comp, int req_comp)
{
   float *result;
   stbi__context s;
   stbi__start_callbacks(&s, (stbi_io_callbacks *) clbk, user);
   result = stbi__loadf_main(&s,x,y,comp,req_comp);
   stbi__stop(&s);
   return result;
}

#ifndef STBI_NO_STDIO
STBIDEF float *stbi_loadf(char const *filename, int *x, int *y, int *comp, int req_comp)
{
   float *result;
   FILE *f = stbi__fopen(filename, "rb");
   if (!f) return stbi__errpf("can't fopen", "Unable to open file");
   result = stbi_loadf_from_file(f,x,y,comp,req_comp);
   fclose(f);
   return result;
}

STBIDEF float *stbi_loadf_from_file(FILE *f, int *x, int *y, int *comp, int req_comp)
{
   float *result;
   stbi__context s;
   stbi__start_file(&s,f);
   result = stbi__loadf_main(&s,x,y,comp,req_comp);
   stbi__stop(&s);
   return result;
}
#endif // !STBI_NO_STDIO

#endif // !STBI_NO_LINEAR

// these is-hdr-or-not is defined independent of whether STBI_NO_LINEAR is
// defined, for API simplicity; if STBI_NO_LINEAR is defined, it always
// reports false!

STBIDEF int stbi_is_hdr_from_memory(stbi_uc const *buffer, int len)
{
   #ifndef STBI_NO_HDR
   stbi__context s;
   stbi__start_mem(&s,buffer,len);
   return stbi__hdr_test(&s);
   #else
   STBI_NOTUSED(buffer);
   STBI_NOTUSED(len);
   return 0;
   #endif
}

#ifndef STBI_NO_STDIO
STBIDEF int      stbi_is_hdr          (char const *filename)
{
   FILE *f = stbi__fopen(filename, "rb");
   int result=0;
   if (f) {
      result = stbi_is_hdr_from_file(f);
      fclose(f);
   }
   return result;
}

STBIDEF int stbi_is_hdr_from_file(FILE *f)
{
   #ifndef STBI_NO_HDR
   int res;
   stbi__context s;
   stbi__start_file(&s,f);
   res = stbi__hdr_test(&s);
   stbi__stop(&s);
   return res;
   #else
   STBI_NOTUSED(f);
   return 0;
   #endif
}
#endif // !STBI_NO_STDIO

STBIDEF int      stbi_is_hdr_from_callbacks(stbi_io_callbacks const *clbk, void *user)
{
   #ifndef STBI_NO_HDR
   int result;
   stbi__context s;
   stbi__start_callbacks(&s, (stbi_io_callbacks *) clbk, user);
   result = stbi__hdr_test(&s);
   stbi__stop(&s);
   return result;
   #else
   STBI_NOTUSED(clbk);
   STBI_NOTUSED(user);
   return 0;
   #endif
}

#ifndef STBI_NO_LINEAR
static float stbi__l2h_gamma=2.2f, stbi__l2h_scale=1.0f;

STBIDEF void   stbi_ldr_to_hdr_gamma(float gamma) { stbi__l2h_gamma = gamma; }
STBIDEF void   stbi_ldr_to_hdr_scale(float scale) { stbi__l2h_scale = scale; }
#endif

static float stbi__h2l_gamma_i=1.0f/2.2f, stbi__h2l_scale_i=1.0f;

STBIDEF void   stbi_hdr_to_ldr_gamma(float gamma) { stbi__h2l_gamma_i = 1/gamma; }
STBIDEF void   stbi_hdr_to_ldr_scale(float scale) { stbi__h2l_scale_i = 1/scale; }


//////////////////////////////////////////////////////////////////////////////
//
// Common code used by all image loaders
//

enum
{
   STBI__SCAN_load=0,
   STBI__SCAN_type,
   STBI__SCAN_header
};

static void stbi__refill_buffer(stbi__context *s)
{
   int n = (s->io.read)(s->io_user_data,(char*)s->buffer_start,s->buflen);
   s->callback_already_read += (int) (s->img_buffer - s->img_buffer_original);
   if (n == 0) {
      // at end of file, treat same as if from memory, but need to handle case
      // where s->img_buffer isn't pointing to safe memory, e.g. 0-byte file
      s->read_from_callbacks = 0;
      s->img_buffer = s->buffer_start;
      s->img_buffer_end = s->buffer_start+1;
      *s->img_buffer = 0;
   } else {
      s->img_buffer = s->buffer_start;
      s->img_buffer_end = s->buffer_start + n;
   }
}

stbi_inline static stbi_uc stbi__get8(stbi__context *s)
{
   if (s->img_buffer < s->img_buffer_end)
      return *s->img_buffer++;
   if (s->read_from_callbacks) {
      stbi__refill_buffer(s);
      return *s->img_buffer++;
   }
   return 0;
}

#if defined(STBI_NO_JPEG) && defined(STBI_NO_HDR) && defined(STBI_NO_PNM)
// nothing
#else
stbi_inline static int stbi__at_eof(stbi__context *s)
{
   if (s->io.read) {
      if (!(s->io.eof)(s->io_user_data)) return 0;
      // if feof() is true, check if buffer = end
      // special case: we've only got the special 0 character at the end
      if (s->read_from_callbacks == 0) return 1;
   }

   return s->img_buffer >= s->img_buffer_end;
}
#endif

#if defined(STBI_NO_JPEG) && defined(STBI_NO_PNG) && defined(STBI_NO_BMP) && defined(STBI_NO_PSD) && defined(STBI_NO_TGA) && defined(STBI_NO_GIF)
// nothing
#else
static void stbi__skip(stbi__context *s, int n)
{
   if (n == 0) return;  // already there!
   if (n < 0) {
      s->img_buffer = s->img_buffer_end;
      return;
   }
   if (s->io.read) {
      int blen = (int) (s->img_buffer_end - s->img_buffer);
      if (blen < n) {
         s->img_buffer = s->img_buffer_end;
         (s->io.skip)(s->io_user_data, n - blen);
         return;
      }
   }
   s->img_buffer += n;
}
#endif

#if defined(STBI_NO_PNG) && defined(STBI_NO_TGA) && defined(STBI_NO_PNM)
// nothing
#else
static int stbi__getn(stbi__context *s, stbi_uc *buffer, int n)
{
   if (n <= 0) return 1;
   if (s->io.read) {
      int blen = (int) (s->img_buffer_end - s->img_buffer);
      if (blen < n) {
         int res, count;

         memcpy(buffer, s->img_buffer, blen);

         count = (s->io.read)(s->io_user_data, (char*) buffer + blen, n - blen);
         res = (count == (n-blen));
         s->img_buffer = s->img_buffer_end;
         return res;
      }
   }

   if (n <= s->img_buffer_end - s->img_buffer) {
      memcpy(buffer, s->img_buffer, n);
      s->img_buffer += n;
      return 1;
   } else
      return 0;
}
#endif

#if defined(STBI_NO_JPEG) && defined(STBI_NO_PNG) && defined(STBI_NO_PSD)
// nothing
#else
static int stbi__get16be(stbi__context *s)
{
   int z = stbi__get8(s);
   return (z << 8) + stbi__get8(s);
}
#endif

#if defined(STBI_NO_PNG) && defined(STBI_NO_PSD)
// nothing
#else
static stbi__uint32 stbi__get32be(stbi__context *s)
{
   stbi__uint32 z = stbi__get16be(s);
   return (z << 16) + stbi__get16be(s);
}
#endif

#if defined(STBI_NO_BMP) && defined(STBI_NO_TGA) && defined(STBI_NO_GIF)
// nothing
#else
static int stbi__get16le(stbi__context *s)
{
   int z = stbi__get8(s);
   return z + (stbi__get8(s) << 8);
}
#endif

#ifndef STBI_NO_BMP
static stbi__uint32 stbi__get32le(stbi__context *s)
{
   stbi__uint32 z = stbi__get16le(s);
   z += (stbi__uint32)stbi__get16le(s) << 16;
   return z;
}
#endif

#define STBI__BYTECAST(x)  ((stbi_uc) ((x) & 255))  // truncate int to byte without warnings

#if defined(STBI_NO_JPEG) && defined(STBI_NO_PNG) && defined(STBI_NO_BMP) && defined(STBI_NO_PSD) && defined(STBI_NO_TGA) && defined(STBI_NO_GIF) && defined(STBI_NO_PNM)
// nothing
#else
//////////////////////////////////////////////////////////////////////////////
//
//  generic converter from built-in img_n to req_comp
//    individual types do this automatically as much as possible (e.g. jpeg
//    does all cases internally since it needs to colorspace convert anyway,
//    and it never has alpha, so very few cases ). png can automatically
//    interleave an alpha=255 channel, but falls back to this for other cases
//
//  assume data buffer is malloced, so malloc a new one and free that one
//  only failure mode is malloc failing

static stbi_uc stbi__compute_y(int r, int g, int b)
{
   return (stbi_uc) (((r*77) + (g*150) +  (29*b)) >> 8);
}
#endif

#if defined(STBI_NO_PNG) && defined(STBI_NO_BMP) && defined(STBI_NO_PSD) && defined(STBI_NO_TGA) && defined(STBI_NO_GIF) && defined(STBI_NO_PNM)
// nothing
#else
static unsigned char *stbi__convert_format(unsigned char *data, int img_n, int req_comp, unsigned int x, unsigned int y)
{
   int i,j;
   unsigned char *good;

   if (req_comp == img_n || !data) return data;
   STBI_ASSERT(req_comp >= 1 && req_comp <= 4);

   good = (unsigned char *) stbi__malloc_mad3(req_comp, x, y, 0);
   if (good == NULL) {
      STBI_FREE(data);
      return stbi__errpuc("outofmem", "Out of memory");
   }

   for (j=0; j < (int) y; ++j) {
      unsigned char *src  = data + j * x * img_n   ;
      unsigned char *dest = good + j * x * req_comp;

      #define STBI__COMBO(a,b)  ((a)*8+(b))
      #define STBI__CASE(a,b)   case STBI__COMBO(a,b): for(i=x-1; i >= 0; --i, src += a, dest += b)
      // convert source image with img_n components to one with req_comp components;
      // avoid switch per pixel, so use switch per scanline and massive macros
      switch (STBI__COMBO(img_n, req_comp)) {
         STBI__CASE(1,2) { dest[0]=src[0]; dest[1]=255;                                     } break;
         STBI__CASE(1,3) { dest[0]=dest[1]=dest[2]=src[0];                                  } break;
         STBI__CASE(1,4) { dest[0]=dest[1]=dest[2]=src[0]; dest[3]=255;                     } break;
         STBI__CASE(2,1) { dest[0]=src[0];                                                  } break;
         STBI__CASE(2,3) { dest[0]=dest[1]=dest[2]=src[0];                                  } break;
         STBI__CASE(2,4) { dest[0]=dest[1]=dest[2]=src[0]; dest[3]=src[1];                  } break;
         STBI__CASE(3,4) { dest[0]=src[0];dest[1]=src[1];dest[2]=src[2];dest[3]=255;        } break;
         STBI__CASE(3,1) { dest[0]=stbi__compute_y(src[0],src[1],src[2]);                   } break;
         STBI__CASE(3,2) { dest[0]=stbi__compute_y(src[0],src[1],src[2]); dest[1] = 255;    } break;
         STBI__CASE(4,1) { dest[0]=stbi__compute_y(src[0],src[1],src[2]);                   } break;
         STBI__CASE(4,2) { dest[0]=stbi__compute_y(src[0],src[1],src[2]); dest[1] = src[3]; } break;
         STBI__CASE(4,3) { dest[0]=src[0];dest[1]=src[1];dest[2]=src[2];                    } break;
         default: STBI_ASSERT(0); STBI_FREE(data); STBI_FREE(good); return stbi__errpuc("unsupported", "Unsupported format conversion");
      }
      #undef STBI__CASE
   }

   STBI_FREE(data);
   return good;
}
#endif

#if defined(STBI_NO_PNG) && defined(STBI_NO_PSD) && defined(STBI_NO_PNM)
// nothing
#else
static stbi__uint16 stbi__compute_y_16(int r, int g, int b)
{
   return (stbi__uint16) (((r*77) + (g*150) +  (29*b)) >> 8);
}
#endif

#if defined(STBI_NO_PNG) && defined(STBI_NO_PSD) && defined(STBI_NO_PNM)
// nothing
#else
static stbi__uint16 *stbi__convert_format16(stbi__uint16 *data, int img_n, int req_comp, unsigned int x, unsigned int y)
{
   int i,j;
   stbi__uint16 *good;

   if (req_comp == img_n || !data) return data;
   STBI_ASSERT(req_comp >= 1 && req_comp <= 4);

   good = (stbi__uint16 *) stbi__malloc_mad4(req_comp, x, y, 2, 0);
   if (good == NULL) {
      STBI_FREE(data);
      return (stbi__uint16 *) stbi__errpuc("outofmem", "Out of memory");
   }

   for (j=0; j < (int) y; ++j) {
      stbi__uint16 *src  = data + j * x * img_n   ;
      stbi__uint16 *dest = good + j * x * req_comp;

      #define STBI__COMBO(a,b)  ((a)*8+(b))
      #define STBI__CASE(a,b)   case STBI__COMBO(a,b): for(i=x-1; i >= 0; --i, src += a, dest += b)
      // convert source image with img_n components to one with req_comp components;
      // avoid switch per pixel, so use switch per scanline and massive macros
      switch (STBI__COMBO(img_n, req_comp)) {
         STBI__CASE(1,2) { dest[0]=src[0]; dest[1]=0xffff;                                     } break;
         STBI__CASE(1,3) { dest[0]=dest[1]=dest[2]=src[0];                                     } break;
         STBI__CASE(1,4) { dest[0]=dest[1]=dest[2]=src[0]; dest[3]=0xffff;                     } break;
         STBI__CASE(2,1) { dest[0]=src[0];                                                     } break;
         STBI__CASE(2,3) { dest[0]=dest[1]=dest[2]=src[0];                                     } break;
         STBI__CASE(2,4) { dest[0]=dest[1]=dest[2]=src[0]; dest[3]=src[1];                     } break;
         STBI__CASE(3,4) { dest[0]=src[0];dest[1]=src[1];dest[2]=src[2];dest[3]=0xffff;        } break;
         STBI__CASE(3,1) { dest[0]=stbi__compute_y_16(src[0],src[1],src[2]);                   } break;
         STBI__CASE(3,2) { dest[0]=stbi__compute_y_16(src[0],src[1],src[2]); dest[1] = 0xffff; } break;
         STBI__CASE(4,1) { dest[0]=stbi__compute_y_16(src[0],src[1],src[2]);                   } break;
         STBI__CASE(4,2) { dest[0]=stbi__compute_y_16(src[0],src[1],src[2]); dest[1] = src[3]; } break;
         STBI__CASE(4,3) { dest[0]=src[0];dest[1]=src[1];dest[2]=src[2];                       } break;
         default: STBI_ASSERT(0); STBI_FREE(data); STBI_FREE(good); return (stbi__uint16*) stbi__errpuc("unsupported", "Unsupported format conversion");
      }
      #undef STBI__CASE
   }

   STBI_FREE(data);
   return good;
}
#endif

#ifndef STBI_NO_LINEAR
static float   *stbi__ldr_to_hdr(stbi_uc *data, int x, int y, int comp)
{
   int i,k,n;
   float *output;
   float gamma_lut[256];
   if (!data) return NULL;
   output = (float *) stbi__malloc_mad4(x, y, comp, sizeof(float), 0);
   if (output == NULL) { STBI_FREE(data); return stbi__errpf("outofmem", "Out of memory"); }
   // use a LUT for gamma since there's only 256 possible inputs
   for (i=0; i < 256; ++i) {
      gamma_lut[i] = (float) (pow(i/255.0f, stbi__l2h_gamma) * stbi__l2h_scale);
   }
   // compute number of non-alpha components
   if (comp & 1) n = comp; else n = comp-1;
   for (i=0; i < x*y; ++i) {
      for (k=0; k < n; ++k) {
         output[i*comp + k] = gamma_lut[data[i*comp+k]];
      }
   }
   if (n < comp) {
      for (i=0; i < x*y; ++i) {
         output[i*comp + n] = data[i*comp + n]/255.0f;
      }
   }
   STBI_FREE(data);
   return output;
}
#endif

#ifndef STBI_NO_HDR
#define stbi__float2int(x)   ((int) (x))
static stbi_uc *stbi__hdr_to_ldr(float   *data, int x, int y, int comp)
{
   int i,k,n;
   stbi_uc *output;
   if (!data) return NULL;
   output = (stbi_uc *) stbi__malloc_mad3(x, y, comp, 0);
   if (output == NULL) { STBI_FREE(data); return stbi__errpuc("outofmem", "Out of memory"); }
   // compute number of non-alpha components
   if (comp & 1) n = comp; else n = comp-1;
   for (i=0; i < x*y; ++i) {
      for (k=0; k < n; ++k) {
         float z = (float) pow(data[i*comp+k]*stbi__h2l_scale_i, stbi__h2l_gamma_i) * 255 + 0.5f;
         if (z < 0) z = 0;
         if (z > 255) z = 255;
         output[i*comp + k] = (stbi_uc) stbi__float2int(z);
      }
      if (k < comp) {
         float z = data[i*comp+k] * 255 + 0.5f;
         if (z < 0) z = 0;
         if (z > 255) z = 255;
         output[i*comp + k] = (stbi_uc) stbi__float2int(z);
      }
   }
   STBI_FREE(data);
   return output;
}
#endif

//////////////////////////////////////////////////////////////////////////////
//
//  "baseline" JPEG/JFIF decoder
//
//    simple implementation
//      - doesn't support delayed output of y-dimension
//      - simple interface (only one output format: 8-bit interleaved RGB)
//      - doesn't try to recover corrupt jpegs
//      - doesn't allow partial loading, loading multiple at once
//      - still fast on x86 (copying globals into locals doesn't help x86)
//      - allocates lots of intermediate memory (full size of all components)
//        - non-interleaved case requires this anyway
//        - allows good upsampling (see next)
//    high-quality
//      - upsampled channels are bilinearly interpolated, even across blocks
//      - quality integer IDCT derived from IJG's 'slow'
//    performance
//      - fast huffman; reasonable integer IDCT
//      - some SIMD kernels for common paths on targets with SSE2/NEON
//      - uses a lot of intermediate memory, could cache poorly

#ifndef STBI_NO_JPEG

// huffman decoding acceleration
#define FAST_BITS   9  // larger handles more cases; smaller stomps less cache

typedef struct
{
   stbi_uc  fast[1 << FAST_BITS];
   // weirdly, repacking this into AoS is a 10% speed loss, instead of a win
   stbi__uint16 code[256];
   stbi_uc  values[256];
   stbi_uc  size[257];
   unsigned int maxcode[18];
   int    delta[17];   // old 'firstsymbol' - old 'firstcode'
} stbi__huffman;

typedef struct
{
   stbi__context *s;
   stbi__huffman huff_dc[4];
   stbi__huffman huff_ac[4];
   stbi__uint16 dequant[4][64];
   stbi__int16 fast_ac[4][1 << FAST_BITS];

// sizes for components, interleaved MCUs
   int img_h_max, img_v_max;
   int img_mcu_x, img_mcu_y;
   int img_mcu_w, img_mcu_h;

// definition of jpeg image component
   struct
   {
      int id;
      int h,v;
      int tq;
      int hd,ha;
      int dc_pred;

      int x,y,w2,h2;
      stbi_uc *data;
      void *raw_data, *raw_coeff;
      stbi_uc *linebuf;
      short   *coeff;   // progressive only
      int      coeff_w, coeff_h; // number of 8x8 coefficient blocks
   } img_comp[4];

   stbi__uint32   code_buffer; // jpeg entropy-coded buffer
   int            code_bits;   // number of valid bits
   unsigned char  marker;      // marker seen while filling entropy buffer
   int            nomore;      // flag if we saw a marker so must stop

   int            progressive;
   int            spec_start;
   int            spec_end;
   int            succ_high;
   int            succ_low;
   int            eob_run;
   int            jfif;
   int            app14_color_transform; // Adobe APP14 tag
   int            rgb;

   int scan_n, order[4];
   int restart_interval, todo;

// kernels
   void (*idct_block_kernel)(stbi_uc *out, int out_stride, short data[64]);
   void (*YCbCr_to_RGB_kernel)(stbi_uc *out, const stbi_uc *y, const stbi_uc *pcb, const stbi_uc *pcr, int count, int step);
   stbi_uc *(*resample_row_hv_2_kernel)(stbi_uc *out, stbi_uc *in_near, stbi_uc *in_far, int w, int hs);
} stbi__jpeg;

static int stbi__build_huffman(stbi__huffman *h, int *count)
{
   int i,j,k=0;
   unsigned int code;
   // build size list for each symbol (from JPEG spec)
   for (i=0; i < 16; ++i) {
      for (j=0; j < count[i]; ++j) {
         h->size[k++] = (stbi_uc) (i+1);
         if(k >= 257) return stbi__err("bad size list","Corrupt JPEG");
      }
   }
   h->size[k] = 0;

   // compute actual symbols (from jpeg spec)
   code = 0;
   k = 0;
   for(j=1; j <= 16; ++j) {
      // compute delta to add to code to compute symbol id
      h->delta[j] = k - code;
      if (h->size[k] == j) {
         while (h->size[k] == j)
            h->code[k++] = (stbi__uint16) (code++);
         if (code-1 >= (1u << j)) return stbi__err("bad code lengths","Corrupt JPEG");
      }
      // compute largest code + 1 for this size, preshifted as needed later
      h->maxcode[j] = code << (16-j);
      code <<= 1;
   }
   h->maxcode[j] = 0xffffffff;

   // build non-spec acceleration table; 255 is flag for not-accelerated
   memset(h->fast, 255, 1 << FAST_BITS);
   for (i=0; i < k; ++i) {
      int s = h->size[i];
      if (s <= FAST_BITS) {
         int c = h->code[i] << (FAST_BITS-s);
         int m = 1 << (FAST_BITS-s);
         for (j=0; j < m; ++j) {
            h->fast[c+j] = (stbi_uc) i;
         }
      }
   }
   return 1;
}

// build a table that decodes both magnitude and value of small ACs in
// one go.
static void stbi__build_fast_ac(stbi__int16 *fast_ac, stbi__huffman *h)
{
   int i;
   for (i=0; i < (1 << FAST_BITS); ++i) {
      stbi_uc fast = h->fast[i];
      fast_ac[i] = 0;
      if (fast < 255) {
         int rs = h->values[fast];
         int run = (rs >> 4) & 15;
         int magbits = rs & 15;
         int len = h->size[fast];

         if (magbits && len + magbits <= FAST_BITS) {
            // magnitude code followed by receive_extend code
            int k = ((i << len) & ((1 << FAST_BITS) - 1)) >> (FAST_BITS - magbits);
            int m = 1 << (magbits - 1);
            if (k < m) k += (~0U << magbits) + 1;
            // if the result is small enough, we can fit it in fast_ac table
            if (k >= -128 && k <= 127)
               fast_ac[i] = (stbi__int16) ((k * 256) + (run * 16) + (len + magbits));
         }
      }
   }
}

static void stbi__grow_buffer_unsafe(stbi__jpeg *j)
{
   do {
      unsigned int b = j->nomore ? 0 : stbi__get8(j->s);
      if (b == 0xff) {
         int c = stbi__get8(j->s);
         while (c == 0xff) c = stbi__get8(j->s); // consume fill bytes
         if (c != 0) {
            j->marker = (unsigned char) c;
            j->nomore = 1;
            return;
         }
      }
      j->code_buffer |= b << (24 - j->code_bits);
      j->code_bits += 8;
   } while (j->code_bits <= 24);
}

// (1 << n) - 1
static const stbi__uint32 stbi__bmask[17]={0,1,3,7,15,31,63,127,255,511,1023,2047,4095,8191,16383,32767,65535};

// decode a jpeg huffman value from the bitstream
stbi_inline static int stbi__jpeg_huff_decode(stbi__jpeg *j, stbi__huffman *h)
{
   unsigned int temp;
   int c,k;

   if (j->code_bits < 16) stbi__grow_buffer_unsafe(j);

   // look at the top FAST_BITS and determine what symbol ID it is,
   // if the code is <= FAST_BITS
   c = (j->code_buffer >> (32 - FAST_BITS)) & ((1 << FAST_BITS)-1);
   k = h->fast[c];
   if (k < 255) {
      int s = h->size[k];
      if (s > j->code_bits)
         return -1;
      j->code_buffer <<= s;
      j->code_bits -= s;
      return h->values[k];
   }

   // naive test is to shift the code_buffer down so k bits are
   // valid, then test against maxcode. To speed this up, we've
   // preshifted maxcode left so that it has (16-k) 0s at the
   // end; in other words, regardless of the number of bits, it
   // wants to be compared against something shifted to have 16;
   // that way we don't need to shift inside the loop.
   temp = j->code_buffer >> 16;
   for (k=FAST_BITS+1 ; ; ++k)
      if (temp < h->maxcode[k])
         break;
   if (k == 17) {
      // error! code not found
      j->code_bits -= 16;
      return -1;
   }

   if (k > j->code_bits)
      return -1;

   // convert the huffman code to the symbol id
   c = ((j->code_buffer >> (32 - k)) & stbi__bmask[k]) + h->delta[k];
   if(c < 0 || c >= 256) // symbol id out of bounds!
       return -1;
   STBI_ASSERT((((j->code_buffer) >> (32 - h->size[c])) & stbi__bmask[h->size[c]]) == h->code[c]);

   // convert the id to a symbol
   j->code_bits -= k;
   j->code_buffer <<= k;
   return h->values[c];
}

// bias[n] = (-1<<n) + 1
static const int stbi__jbias[16] = {0,-1,-3,-7,-15,-31,-63,-127,-255,-511,-1023,-2047,-4095,-8191,-16383,-32767};

// combined JPEG 'receive' and JPEG 'extend', since baseline
// always extends everything it receives.
stbi_inline static int stbi__extend_receive(stbi__jpeg *j, int n)
{
   unsigned int k;
   int sgn;
   if (j->code_bits < n) stbi__grow_buffer_unsafe(j);
   if (j->code_bits < n) return 0; // ran out of bits from stream, return 0s intead of continuing

   sgn = j->code_buffer >> 31; // sign bit always in MSB; 0 if MSB clear (positive), 1 if MSB set (negative)
   k = stbi_lrot(j->code_buffer, n);
   j->code_buffer = k & ~stbi__bmask[n];
   k &= stbi__bmask[n];
   j->code_bits -= n;
   return k + (stbi__jbias[n] & (sgn - 1));
}

// get some unsigned bits
stbi_inline static int stbi__jpeg_get_bits(stbi__jpeg *j, int n)
{
   unsigned int k;
   if (j->code_bits < n) stbi__grow_buffer_unsafe(j);
   if (j->code_bits < n) return 0; // ran out of bits from stream, return 0s intead of continuing
   k = stbi_lrot(j->code_buffer, n);
   j->code_buffer = k & ~stbi__bmask[n];
   k &= stbi__bmask[n];
   j->code_bits -= n;
   return k;
}

stbi_inline static int stbi__jpeg_get_bit(stbi__jpeg *j)
{
   unsigned int k;
   if (j->code_bits < 1) stbi__grow_buffer_unsafe(j);
   if (j->code_bits < 1) return 0; // ran out of bits from stream, return 0s intead of continuing
   k = j->code_buffer;
   j->code_buffer <<= 1;
   --j->code_bits;
   return k & 0x80000000;
}

// given a value that's at position X in the zigzag stream,
// where does it appear in the 8x8 matrix coded as row-major?
static const stbi_uc stbi__jpeg_dezigzag[64+15] =
{
    0,  1,  8, 16,  9,  2,  3, 10,
   17, 24, 32, 25, 18, 11,  4,  5,
   12, 19, 26, 33, 40, 48, 41, 34,
   27, 20, 13,  6,  7, 14, 21, 28,
   35, 42, 49, 56, 57, 50, 43, 36,
   29, 22, 15, 23, 30, 37, 44, 51,
   58, 59, 52, 45, 38, 31, 39, 46,
   53, 60, 61, 54, 47, 55, 62, 63,
   // let corrupt input sample past end
   63, 63, 63, 63, 63, 63, 63, 63,
   63, 63, 63, 63, 63, 63, 63
};

// decode one 64-entry block--
static int stbi__jpeg_decode_block(stbi__jpeg *j, short data[64], stbi__huffman *hdc, stbi__huffman *hac, stbi__int16 *fac, int b, stbi__uint16 *dequant)
{
   int diff,dc,k;
   int t;

   if (j->code_bits < 16) stbi__grow_buffer_unsafe(j);
   t = stbi__jpeg_huff_decode(j, hdc);
   if (t < 0 || t > 15) return stbi__err("bad huffman code","Corrupt JPEG");

   // 0 all the ac values now so we can do it 32-bits at a time
   memset(data,0,64*sizeof(data[0]));

   diff = t ? stbi__extend_receive(j, t) : 0;
   if (!stbi__addints_valid(j->img_comp[b].dc_pred, diff)) return stbi__err("bad delta","Corrupt JPEG");
   dc = j->img_comp[b].dc_pred + diff;
   j->img_comp[b].dc_pred = dc;
   if (!stbi__mul2shorts_valid(dc, dequant[0])) return stbi__err("can't merge dc and ac", "Corrupt JPEG");
   data[0] = (short) (dc * dequant[0]);

   // decode AC components, see JPEG spec
   k = 1;
   do {
      unsigned int zig;
      int c,r,s;
      if (j->code_bits < 16) stbi__grow_buffer_unsafe(j);
      c = (j->code_buffer >> (32 - FAST_BITS)) & ((1 << FAST_BITS)-1);
      r = fac[c];
      if (r) { // fast-AC path
         k += (r >> 4) & 15; // run
         s = r & 15; // combined length
         if (s > j->code_bits) return stbi__err("bad huffman code", "Combined length longer than code bits available");
         j->code_buffer <<= s;
         j->code_bits -= s;
         // decode into unzigzag'd location
         zig = stbi__jpeg_dezigzag[k++];
         data[zig] = (short) ((r >> 8) * dequant[zig]);
      } else {
         int rs = stbi__jpeg_huff_decode(j, hac);
         if (rs < 0) return stbi__err("bad huffman code","Corrupt JPEG");
         s = rs & 15;
         r = rs >> 4;
         if (s == 0) {
            if (rs != 0xf0) break; // end block
            k += 16;
         } else {
            k += r;
            // decode into unzigzag'd location
            zig = stbi__jpeg_dezigzag[k++];
            data[zig] = (short) (stbi__extend_receive(j,s) * dequant[zig]);
         }
      }
   } while (k < 64);
   return 1;
}

static int stbi__jpeg_decode_block_prog_dc(stbi__jpeg *j, short data[64], stbi__huffman *hdc, int b)
{
   int diff,dc;
   int t;
   if (j->spec_end != 0) return stbi__err("can't merge dc and ac", "Corrupt JPEG");

   if (j->code_bits < 16) stbi__grow_buffer_unsafe(j);

   if (j->succ_high == 0) {
      // first scan for DC coefficient, must be first
      t = stbi__jpeg_huff_decode(j, hdc);
      if (t < 0 || t > 15) return stbi__err("can't merge dc and ac", "Corrupt JPEG");
      diff = t ? stbi__extend_receive(j, t) : 0;

      if (!stbi__addints_valid(j->img_comp[b].dc_pred, diff)) return stbi__err("bad delta", "Corrupt JPEG");
      dc = j->img_comp[b].dc_pred + diff;
      j->img_comp[b].dc_pred = dc;
      if (!stbi__mul2shorts_valid(dc, 1 << j->succ_low)) return stbi__err("can't merge dc and ac", "Corrupt JPEG");
      data[0] = (short) (dc * (1 << j->succ_low));
   } else {
      // refinement scan for DC coefficient
      if (stbi__jpeg_get_bit(j))
         data[0] += (short) (1 << j->succ_low);
   }
   return 1;
}

// @OPTIMIZE: store non-zigzagged during the decode passes,
// and only de-zigzag when dequantizing
static int stbi__jpeg_decode_block_prog_ac(stbi__jpeg *j, short data[64], stbi__huffman *hac, stbi__int16 *fac)
{
   int k;
   if (j->spec_start == 0) return stbi__err("can't merge dc and ac", "Corrupt JPEG");

   if (j->succ_high == 0) {
      int shift = j->succ_low;

      if (j->eob_run) {
         --j->eob_run;
         return 1;
      }

      k = j->spec_start;
      do {
         unsigned int zig;
         int c,r,s;
         if (j->code_bits < 16) stbi__grow_buffer_unsafe(j);
         c = (j->code_buffer >> (32 - FAST_BITS)) & ((1 << FAST_BITS)-1);
         r = fac[c];
         if (r) { // fast-AC path
            k += (r >> 4) & 15; // run
            s = r & 15; // combined length
            if (s > j->code_bits) return stbi__err("bad huffman code", "Combined length longer than code bits available");
            j->code_buffer <<= s;
            j->code_bits -= s;
            zig = stbi__jpeg_dezigzag[k++];
            data[zig] = (short) ((r >> 8) * (1 << shift));
         } else {
            int rs = stbi__jpeg_huff_decode(j, hac);
            if (rs < 0) return stbi__err("bad huffman code","Corrupt JPEG");
            s = rs & 15;
            r = rs >> 4;
            if (s == 0) {
               if (r < 15) {
                  j->eob_run = (1 << r);
                  if (r)
                     j->eob_run += stbi__jpeg_get_bits(j, r);
                  --j->eob_run;
                  break;
               }
               k += 16;
            } else {
               k += r;
               zig = stbi__jpeg_dezigzag[k++];
               data[zig] = (short) (stbi__extend_receive(j,s) * (1 << shift));
            }
         }
      } while (k <= j->spec_end);
   } else {
      // refinement scan for these AC coefficients

      short bit = (short) (1 << j->succ_low);

      if (j->eob_run) {
         --j->eob_run;
         for (k = j->spec_start; k <= j->spec_end; ++k) {
            short *p = &data[stbi__jpeg_dezigzag[k]];
            if (*p != 0)
               if (stbi__jpeg_get_bit(j))
                  if ((*p & bit)==0) {
                     if (*p > 0)
                        *p += bit;
                     else
                        *p -= bit;
                  }
         }
      } else {
         k = j->spec_start;
         do {
            int r,s;
            int rs = stbi__jpeg_huff_decode(j, hac); // @OPTIMIZE see if we can use the fast path here, advance-by-r is so slow, eh
            if (rs < 0) return stbi__err("bad huffman code","Corrupt JPEG");
            s = rs & 15;
            r = rs >> 4;
            if (s == 0) {
               if (r < 15) {
                  j->eob_run = (1 << r) - 1;
                  if (r)
                     j->eob_run += stbi__jpeg_get_bits(j, r);
                  r = 64; // force end of block
               } else {
                  // r=15 s=0 should write 16 0s, so we just do
                  // a run of 15 0s and then write s (which is 0),
                  // so we don't have to do anything special here
               }
            } else {
               if (s != 1) return stbi__err("bad huffman code", "Corrupt JPEG");
               // sign bit
               if (stbi__jpeg_get_bit(j))
                  s = bit;
               else
                  s = -bit;
            }

            // advance by r
            while (k <= j->spec_end) {
               short *p = &data[stbi__jpeg_dezigzag[k++]];
               if (*p != 0) {
                  if (stbi__jpeg_get_bit(j))
                     if ((*p & bit)==0) {
                        if (*p > 0)
                           *p += bit;
                        else
                           *p -= bit;
                     }
               } else {
                  if (r == 0) {
                     *p = (short) s;
                     break;
                  }
                  --r;
               }
            }
         } while (k <= j->spec_end);
      }
   }
   return 1;
}

// take a -128..127 value and stbi__clamp it and convert to 0..255
stbi_inline static stbi_uc stbi__clamp(int x)
{
   // trick to use a single test to catch both cases
   if ((unsigned int) x > 255) {
      if (x < 0) return 0;
      if (x > 255) return 255;
   }
   return (stbi_uc) x;
}

#define stbi__f2f(x)  ((int) (((x) * 4096 + 0.5f)))
#define stbi__fsh(x)  ((x) * 4096)

// derived from jidctint -- DCT_ISLOW
#define STBI__IDCT_1D(s0,s1,s2,s3,s4,s5,s6,s7) \
   int t0,t1,t2,t3,p1,p2,p3,p4,p5,x0,x1,x2,x3; \
   p2 = s2;                                    \
   p3 = s6;                                    \
   p1 = (p2+p3) * stbi__f2f(0.5411961f);       \
   t2 = p1 + p3*stbi__f2f(-1.847759065f);      \
   t3 = p1 + p2*stbi__f2f( 0.765366865f);      \
   p2 = s0;                                    \
   p3 = s4;                                    \
   t0 = stbi__fsh(p2+p3);                      \
   t1 = stbi__fsh(p2-p3);                      \
   x0 = t0+t3;                                 \
   x3 = t0-t3;                                 \
   x1 = t1+t2;                                 \
   x2 = t1-t2;                                 \
   t0 = s7;                                    \
   t1 = s5;                                    \
   t2 = s3;                                    \
   t3 = s1;                                    \
   p3 = t0+t2;                                 \
   p4 = t1+t3;                                 \
   p1 = t0+t3;                                 \
   p2 = t1+t2;                                 \
   p5 = (p3+p4)*stbi__f2f( 1.175875602f);      \
   t0 = t0*stbi__f2f( 0.298631336f);           \
   t1 = t1*stbi__f2f( 2.053119869f);           \
   t2 = t2*stbi__f2f( 3.072711026f);           \
   t3 = t3*stbi__f2f( 1.501321110f);           \
   p1 = p5 + p1*stbi__f2f(-0.899976223f);      \
   p2 = p5 + p2*stbi__f2f(-2.562915447f);      \
   p3 = p3*stbi__f2f(-1.961570560f);           \
   p4 = p4*stbi__f2f(-0.390180644f);           \
   t3 += p1+p4;                                \
   t2 += p2+p3;                                \
   t1 += p2+p4;                                \
   t0 += p1+p3;

static void stbi__idct_block(stbi_uc *out, int out_stride, short data[64])
{
   int i,val[64],*v=val;
   stbi_uc *o;
   short *d = data;

   // columns
   for (i=0; i < 8; ++i,++d, ++v) {
      // if all zeroes, shortcut -- this avoids dequantizing 0s and IDCTing
      if (d[ 8]==0 && d[16]==0 && d[24]==0 && d[32]==0
           && d[40]==0 && d[48]==0 && d[56]==0) {
         //    no shortcut                 0     seconds
         //    (1|2|3|4|5|6|7)==0          0     seconds
         //    all separate               -0.047 seconds
         //    1 && 2|3 && 4|5 && 6|7:    -0.047 seconds
         int dcterm = d[0]*4;
         v[0] = v[8] = v[16] = v[24] = v[32] = v[40] = v[48] = v[56] = dcterm;
      } else {
         STBI__IDCT_1D(d[ 0],d[ 8],d[16],d[24],d[32],d[40],d[48],d[56])
         // constants scaled things up by 1<<12; let's bring them back
         // down, but keep 2 extra bits of precision
         x0 += 512; x1 += 512; x2 += 512; x3 += 512;
         v[ 0] = (x0+t3) >> 10;
         v[56] = (x0-t3) >> 10;
         v[ 8] = (x1+t2) >> 10;
         v[48] = (x1-t2) >> 10;
         v[16] = (x2+t1) >> 10;
         v[40] = (x2-t1) >> 10;
         v[24] = (x3+t0) >> 10;
         v[32] = (x3-t0) >> 10;
      }
   }

   for (i=0, v=val, o=out; i < 8; ++i,v+=8,o+=out_stride) {
      // no fast case since the first 1D IDCT spread components out
      STBI__IDCT_1D(v[0],v[1],v[2],v[3],v[4],v[5],v[6],v[7])
      // constants scaled things up by 1<<12, plus we had 1<<2 from first
      // loop, plus horizontal and vertical each scale by sqrt(8) so together
      // we've got an extra 1<<3, so 1<<17 total we need to remove.
      // so we want to round that, which means adding 0.5 * 1<<17,
      // aka 65536. Also, we'll end up with -128 to 127 that we want
      // to encode as 0..255 by adding 128, so we'll add that before the shift
      x0 += 65536 + (128<<17);
      x1 += 65536 + (128<<17);
      x2 += 65536 + (128<<17);
      x3 += 65536 + (128<<17);
      // tried computing the shifts into temps, or'ing the temps to see
      // if any were out of range, but that was slower
      o[0] = stbi__clamp((x0+t3) >> 17);
      o[7] = stbi__clamp((x0-t3) >> 17);
      o[1] = stbi__clamp((x1+t2) >> 17);
      o[6] = stbi__clamp((x1-t2) >> 17);
      o[2] = stbi__clamp((x2+t1) >> 17);
      o[5] = stbi__clamp((x2-t1) >> 17);
      o[3] = stbi__clamp((x3+t0) >> 17);
      o[4] = stbi__clamp((x3-t0) >> 17);
   }
}

#ifdef STBI__SSE2
// sse2 integer IDCT. not the fastest possible implementation but it
// produces bit-identical results to the generic C version so it's
// fully "transparent".
static void stbi__idct_simd(stbi_uc *out, int out_stride, short data[64])
{
   // This is constructed to match our regular (generic) integer IDCT exactly.
   __m128i row0, row1, row2, row3, row4, row5, row6, row7;
   __m128i tmp;

   // dot product constant: even elems=x, odd elems=y
   #define dct_const(x,y)  _mm_setr_epi16((x),(y),(x),(y),(x),(y),(x),(y))

   // out(0) = c0[even]*x + c0[odd]*y   (c0, x, y 16-bit, out 32-bit)
   // out(1) = c1[even]*x + c1[odd]*y
   #define dct_rot(out0,out1, x,y,c0,c1) \
      __m128i c0##lo = _mm_unpacklo_epi16((x),(y)); \
      __m128i c0##hi = _mm_unpackhi_epi16((x),(y)); \
      __m128i out0##_l = _mm_madd_epi16(c0##lo, c0); \
      __m128i out0##_h = _mm_madd_epi16(c0##hi, c0); \
      __m128i out1##_l = _mm_madd_epi16(c0##lo, c1); \
      __m128i out1##_h = _mm_madd_epi16(c0##hi, c1)

   // out = in << 12  (in 16-bit, out 32-bit)
   #define dct_widen(out, in) \
      __m128i out##_l = _mm_srai_epi32(_mm_unpacklo_epi16(_mm_setzero_si128(), (in)), 4); \
      __m128i out##_h = _mm_srai_epi32(_mm_unpackhi_epi16(_mm_setzero_si128(), (in)), 4)

   // wide add
   #define dct_wadd(out, a, b) \
      __m128i out##_l = _mm_add_epi32(a##_l, b##_l); \
      __m128i out##_h = _mm_add_epi32(a##_h, b##_h)

   // wide sub
   #define dct_wsub(out, a, b) \
      __m128i out##_l = _mm_sub_epi32(a##_l, b##_l); \
      __m128i out##_h = _mm_sub_epi32(a##_h, b##_h)

   // butterfly a/b, add bias, then shift by "s" and pack
   #define dct_bfly32o(out0, out1, a,b,bias,s) \
      { \
         __m128i abiased_l = _mm_add_epi32(a##_l, bias); \
         __m128i abiased_h = _mm_add_epi32(a##_h, bias); \
         dct_wadd(sum, abiased, b); \
         dct_wsub(dif, abiased, b); \
         out0 = _mm_packs_epi32(_mm_srai_epi32(sum_l, s), _mm_srai_epi32(sum_h, s)); \
         out1 = _mm_packs_epi32(_mm_srai_epi32(dif_l, s), _mm_srai_epi32(dif_h, s)); \
      }

   // 8-bit interleave step (for transposes)
   #define dct_interleave8(a, b) \
      tmp = a; \
      a = _mm_unpacklo_epi8(a, b); \
      b = _mm_unpackhi_epi8(tmp, b)

   // 16-bit interleave step (for transposes)
   #define dct_interleave16(a, b) \
      tmp = a; \
      a = _mm_unpacklo_epi16(a, b); \
      b = _mm_unpackhi_epi16(tmp, b)

   #define dct_pass(bias,shift) \
      { \
         /* even part */ \
         dct_rot(t2e,t3e, row2,row6, rot0_0,rot0_1); \
         __m128i sum04 = _mm_add_epi16(row0, row4); \
         __m128i dif04 = _mm_sub_epi16(row0, row4); \
         dct_widen(t0e, sum04); \
         dct_widen(t1e, dif04); \
         dct_wadd(x0, t0e, t3e); \
         dct_wsub(x3, t0e, t3e); \
         dct_wadd(x1, t1e, t2e); \
         dct_wsub(x2, t1e, t2e); \
         /* odd part */ \
         dct_rot(y0o,y2o, row7,row3, rot2_0,rot2_1); \
         dct_rot(y1o,y3o, row5,row1, rot3_0,rot3_1); \
         __m128i sum17 = _mm_add_epi16(row1, row7); \
         __m128i sum35 = _mm_add_epi16(row3, row5); \
         dct_rot(y4o,y5o, sum17,sum35, rot1_0,rot1_1); \
         dct_wadd(x4, y0o, y4o); \
         dct_wadd(x5, y1o, y5o); \
         dct_wadd(x6, y2o, y5o); \
         dct_wadd(x7, y3o, y4o); \
         dct_bfly32o(row0,row7, x0,x7,bias,shift); \
         dct_bfly32o(row1,row6, x1,x6,bias,shift); \
         dct_bfly32o(row2,row5, x2,x5,bias,shift); \
         dct_bfly32o(row3,row4, x3,x4,bias,shift); \
      }

   __m128i rot0_0 = dct_const(stbi__f2f(0.5411961f), stbi__f2f(0.5411961f) + stbi__f2f(-1.847759065f));
   __m128i rot0_1 = dct_const(stbi__f2f(0.5411961f) + stbi__f2f( 0.765366865f), stbi__f2f(0.5411961f));
   __m128i rot1_0 = dct_const(stbi__f2f(1.175875602f) + stbi__f2f(-0.899976223f), stbi__f2f(1.175875602f));
   __m128i rot1_1 = dct_const(stbi__f2f(1.175875602f), stbi__f2f(1.175875602f) + stbi__f2f(-2.562915447f));
   __m128i rot2_0 = dct_const(stbi__f2f(-1.961570560f) + stbi__f2f( 0.298631336f), stbi__f2f(-1.961570560f));
   __m128i rot2_1 = dct_const(stbi__f2f(-1.961570560f), stbi__f2f(-1.961570560f) + stbi__f2f( 3.072711026f));
   __m128i rot3_0 = dct_const(stbi__f2f(-0.390180644f) + stbi__f2f( 2.053119869f), stbi__f2f(-0.390180644f));
   __m128i rot3_1 = dct_const(stbi__f2f(-0.390180644f), stbi__f2f(-0.390180644f) + stbi__f2f( 1.501321110f));

   // rounding biases in column/row passes, see stbi__idct_block for explanation.
   __m128i bias_0 = _mm_set1_epi32(512);
   __m128i bias_1 = _mm_set1_epi32(65536 + (128<<17));

   // load
   row0 = _mm_load_si128((const __m128i *) (data + 0*8));
   row1 = _mm_load_si128((const __m128i *) (data + 1*8));
   row2 = _mm_load_si128((const __m128i *) (data + 2*8));
   row3 = _mm_load_si128((const __m128i *) (data + 3*8));
   row4 = _mm_load_si128((const __m128i *) (data + 4*8));
   row5 = _mm_load_si128((const __m128i *) (data + 5*8));
   row6 = _mm_load_si128((const __m128i *) (data + 6*8));
   row7 = _mm_load_si128((const __m128i *) (data + 7*8));

   // column pass
   dct_pass(bias_0, 10);

   {
      // 16bit 8x8 transpose pass 1
      dct_interleave16(row0, row4);
      dct_interleave16(row1, row5);
      dct_interleave16(row2, row6);
      dct_interleave16(row3, row7);

      // transpose pass 2
      dct_interleave16(row0, row2);
      dct_interleave16(row1, row3);
      dct_interleave16(row4, row6);
      dct_interleave16(row5, row7);

      // transpose pass 3
      dct_interleave16(row0, row1);
      dct_interleave16(row2, row3);
      dct_interleave16(row4, row5);
      dct_interleave16(row6, row7);
   }

   // row pass
   dct_pass(bias_1, 17);

   {
      // pack
      __m128i p0 = _mm_packus_epi16(row0, row1); // a0a1a2a3...a7b0b1b2b3...b7
      __m128i p1 = _mm_packus_epi16(row2, row3);
      __m128i p2 = _mm_packus_epi16(row4, row5);
      __m128i p3 = _mm_packus_epi16(row6, row7);

      // 8bit 8x8 transpose pass 1
      dct_interleave8(p0, p2); // a0e0a1e1...
      dct_interleave8(p1, p3); // c0g0c1g1...

      // transpose pass 2
      dct_interleave8(p0, p1); // a0c0e0g0...
      dct_interleave8(p2, p3); // b0d0f0h0...

      // transpose pass 3
      dct_interleave8(p0, p2); // a0b0c0d0...
      dct_interleave8(p1, p3); // a4b4c4d4...

      // store
      _mm_storel_epi64((__m128i *) out, p0); out += out_stride;
      _mm_storel_epi64((__m128i *) out, _mm_shuffle_epi32(p0, 0x4e)); out += out_stride;
      _mm_storel_epi64((__m128i *) out, p2); out += out_stride;
      _mm_storel_epi64((__m128i *) out, _mm_shuffle_epi32(p2, 0x4e)); out += out_stride;
      _mm_storel_epi64((__m128i *) out, p1); out += out_stride;
      _mm_storel_epi64((__m128i *) out, _mm_shuffle_epi32(p1, 0x4e)); out += out_stride;
      _mm_storel_epi64((__m128i *) out, p3); out += out_stride;
      _mm_storel_epi64((__m128i *) out, _mm_shuffle_epi32(p3, 0x4e));
   }

#undef dct_const
#undef dct_rot
#undef dct_widen
#undef dct_wadd
#undef dct_wsub
#undef dct_bfly32o
#undef dct_interleave8
#undef dct_interleave16
#undef dct_pass
}

#endif // STBI__SSE2

#ifdef STBI_NEON

// NEON integer IDCT. should produce bit-identical
// results to the generic C version.
static void stbi__idct_simd(stbi_uc *out, int out_stride, short data[64])
{
   int16x8_t row0, row1, row2, row3, row4, row5, row6, row7;

   int16x4_t rot0_0 = vdup_n_s16(stbi__f2f(0.5411961f));
   int16x4_t rot0_1 = vdup_n_s16(stbi__f2f(-1.847759065f));
   int16x4_t rot0_2 = vdup_n_s16(stbi__f2f( 0.765366865f));
   int16x4_t rot1_0 = vdup_n_s16(stbi__f2f( 1.175875602f));
   int16x4_t rot1_1 = vdup_n_s16(stbi__f2f(-0.899976223f));
   int16x4_t rot1_2 = vdup_n_s16(stbi__f2f(-2.562915447f));
   int16x4_t rot2_0 = vdup_n_s16(stbi__f2f(-1.961570560f));
   int16x4_t rot2_1 = vdup_n_s16(stbi__f2f(-0.390180644f));
   int16x4_t rot3_0 = vdup_n_s16(stbi__f2f( 0.298631336f));
   int16x4_t rot3_1 = vdup_n_s16(stbi__f2f( 2.053119869f));
   int16x4_t rot3_2 = vdup_n_s16(stbi__f2f( 3.072711026f));
   int16x4_t rot3_3 = vdup_n_s16(stbi__f2f( 1.501321110f));

#define dct_long_mul(out, inq, coeff) \
   int32x4_t out##_l = vmull_s16(vget_low_s16(inq), coeff); \
   int32x4_t out##_h = vmull_s16(vget_high_s16(inq), coeff)

#define dct_long_mac(out, acc, inq, coeff) \
   int32x4_t out##_l = vmlal_s16(acc##_l, vget_low_s16(inq), coeff); \
   int32x4_t out##_h = vmlal_s16(acc##_h, vget_high_s16(inq), coeff)

#define dct_widen(out, inq) \
   int32x4_t out##_l = vshll_n_s16(vget_low_s16(inq), 12); \
   int32x4_t out##_h = vshll_n_s16(vget_high_s16(inq), 12)

// wide add
#define dct_wadd(out, a, b) \
   int32x4_t out##_l = vaddq_s32(a##_l, b##_l); \
   int32x4_t out##_h = vaddq_s32(a##_h, b##_h)

// wide sub
#define dct_wsub(out, a, b) \
   int32x4_t out##_l = vsubq_s32(a##_l, b##_l); \
   int32x4_t out##_h = vsubq_s32(a##_h, b##_h)

// butterfly a/b, then shift using "shiftop" by "s" and pack
#define dct_bfly32o(out0,out1, a,b,shiftop,s) \
   { \
      dct_wadd(sum, a, b); \
      dct_wsub(dif, a, b); \
      out0 = vcombine_s16(shiftop(sum_l, s), shiftop(sum_h, s)); \
      out1 = vcombine_s16(shiftop(dif_l, s), shiftop(dif_h, s)); \
   }

#define dct_pass(shiftop, shift) \
   { \
      /* even part */ \
      int16x8_t sum26 = vaddq_s16(row2, row6); \
      dct_long_mul(p1e, sum26, rot0_0); \
      dct_long_mac(t2e, p1e, row6, rot0_1); \
      dct_long_mac(t3e, p1e, row2, rot0_2); \
      int16x8_t sum04 = vaddq_s16(row0, row4); \
      int16x8_t dif04 = vsubq_s16(row0, row4); \
      dct_widen(t0e, sum04); \
      dct_widen(t1e, dif04); \
      dct_wadd(x0, t0e, t3e); \
      dct_wsub(x3, t0e, t3e); \
      dct_wadd(x1, t1e, t2e); \
      dct_wsub(x2, t1e, t2e); \
      /* odd part */ \
      int16x8_t sum15 = vaddq_s16(row1, row5); \
      int16x8_t sum17 = vaddq_s16(row1, row7); \
      int16x8_t sum35 = vaddq_s16(row3, row5); \
      int16x8_t sum37 = vaddq_s16(row3, row7); \
      int16x8_t sumodd = vaddq_s16(sum17, sum35); \
      dct_long_mul(p5o, sumodd, rot1_0); \
      dct_long_mac(p1o, p5o, sum17, rot1_1); \
      dct_long_mac(p2o, p5o, sum35, rot1_2); \
      dct_long_mul(p3o, sum37, rot2_0); \
      dct_long_mul(p4o, sum15, rot2_1); \
      dct_wadd(sump13o, p1o, p3o); \
      dct_wadd(sump24o, p2o, p4o); \
      dct_wadd(sump23o, p2o, p3o); \
      dct_wadd(sump14o, p1o, p4o); \
      dct_long_mac(x4, sump13o, row7, rot3_0); \
      dct_long_mac(x5, sump24o, row5, rot3_1); \
      dct_long_mac(x6, sump23o, row3, rot3_2); \
      dct_long_mac(x7, sump14o, row1, rot3_3); \
      dct_bfly32o(row0,row7, x0,x7,shiftop,shift); \
      dct_bfly32o(row1,row6, x1,x6,shiftop,shift); \
      dct_bfly32o(row2,row5, x2,x5,shiftop,shift); \
      dct_bfly32o(row3,row4, x3,x4,shiftop,shift); \
   }

   // load
   row0 = vld1q_s16(data + 0*8);
   row1 = vld1q_s16(data + 1*8);
   row2 = vld1q_s16(data + 2*8);
   row3 = vld1q_s16(data + 3*8);
   row4 = vld1q_s16(data + 4*8);
   row5 = vld1q_s16(data + 5*8);
   row6 = vld1q_s16(data + 6*8);
   row7 = vld1q_s16(data + 7*8);

   // add DC bias
   row0 = vaddq_s16(row0, vsetq_lane_s16(1024, vdupq_n_s16(0), 0));

   // column pass
   dct_pass(vrshrn_n_s32, 10);

   // 16bit 8x8 transpose
   {
// these three map to a single VTRN.16, VTRN.32, and VSWP, respectively.
// whether compilers actually get this is another story, sadly.
#define dct_trn16(x, y) { int16x8x2_t t = vtrnq_s16(x, y); x = t.val[0]; y = t.val[1]; }
#define dct_trn32(x, y) { int32x4x2_t t = vtrnq_s32(vreinterpretq_s32_s16(x), vreinterpretq_s32_s16(y)); x = vreinterpretq_s16_s32(t.val[0]); y = vreinterpretq_s16_s32(t.val[1]); }
#define dct_trn64(x, y) { int16x8_t x0 = x; int16x8_t y0 = y; x = vcombine_s16(vget_low_s16(x0), vget_low_s16(y0)); y = vcombine_s16(vget_high_s16(x0), vget_high_s16(y0)); }

      // pass 1
      dct_trn16(row0, row1); // a0b0a2b2a4b4a6b6
      dct_trn16(row2, row3);
      dct_trn16(row4, row5);
      dct_trn16(row6, row7);

      // pass 2
      dct_trn32(row0, row2); // a0b0c0d0a4b4c4d4
      dct_trn32(row1, row3);
      dct_trn32(row4, row6);
      dct_trn32(row5, row7);

      // pass 3
      dct_trn64(row0, row4); // a0b0c0d0e0f0g0h0
      dct_trn64(row1, row5);
      dct_trn64(row2, row6);
      dct_trn64(row3, row7);

#undef dct_trn16
#undef dct_trn32
#undef dct_trn64
   }

   // row pass
   // vrshrn_n_s32 only supports shifts up to 16, we need
   // 17. so do a non-rounding shift of 16 first then follow
   // up with a rounding shift by 1.
   dct_pass(vshrn_n_s32, 16);

   {
      // pack and round
      uint8x8_t p0 = vqrshrun_n_s16(row0, 1);
      uint8x8_t p1 = vqrshrun_n_s16(row1, 1);
      uint8x8_t p2 = vqrshrun_n_s16(row2, 1);
      uint8x8_t p3 = vqrshrun_n_s16(row3, 1);
      uint8x8_t p4 = vqrshrun_n_s16(row4, 1);
      uint8x8_t p5 = vqrshrun_n_s16(row5, 1);
      uint8x8_t p6 = vqrshrun_n_s16(row6, 1);
      uint8x8_t p7 = vqrshrun_n_s16(row7, 1);

      // again, these can translate into one instruction, but often don't.
#define dct_trn8_8(x, y) { uint8x8x2_t t = vtrn_u8(x, y); x = t.val[0]; y = t.val[1]; }
#define dct_trn8_16(x, y) { uint16x4x2_t t = vtrn_u16(vreinterpret_u16_u8(x), vreinterpret_u16_u8(y)); x = vreinterpret_u8_u16(t.val[0]); y = vreinterpret_u8_u16(t.val[1]); }
#define dct_trn8_32(x, y) { uint32x2x2_t t = vtrn_u32(vreinterpret_u32_u8(x), vreinterpret_u32_u8(y)); x = vreinterpret_u8_u32(t.val[0]); y = vreinterpret_u8_u32(t.val[1]); }

      // sadly can't use interleaved stores here since we only write
      // 8 bytes to each scan line!

      // 8x8 8-bit transpose pass 1
      dct_trn8_8(p0, p1);
      dct_trn8_8(p2, p3);
      dct_trn8_8(p4, p5);
      dct_trn8_8(p6, p7);

      // pass 2
      dct_trn8_16(p0, p2);
      dct_trn8_16(p1, p3);
      dct_trn8_16(p4, p6);
      dct_trn8_16(p5, p7);

      // pass 3
      dct_trn8_32(p0, p4);
      dct_trn8_32(p1, p5);
      dct_trn8_32(p2, p6);
      dct_trn8_32(p3, p7);

      // store
      vst1_u8(out, p0); out += out_stride;
      vst1_u8(out, p1); out += out_stride;
      vst1_u8(out, p2); out += out_stride;
      vst1_u8(out, p3); out += out_stride;
      vst1_u8(out, p4); out += out_stride;
      vst1_u8(out, p5); out += out_stride;
      vst1_u8(out, p6); out += out_stride;
      vst1_u8(out, p7);

#undef dct_trn8_8
#undef dct_trn8_16
#undef dct_trn8_32
   }

#undef dct_long_mul
#undef dct_long_mac
#undef dct_widen
#undef dct_wadd
#undef dct_wsub
#undef dct_bfly32o
#undef dct_pass
}

#endif // STBI_NEON

#define STBI__MARKER_none  0xff
// if there's a pending marker from the entropy stream, return that
// otherwise, fetch from the stream and get a marker. if there's no
// marker, return 0xff, which is never a valid marker value
static stbi_uc stbi__get_marker(stbi__jpeg *j)
{
   stbi_uc x;
   if (j->marker != STBI__MARKER_none) { x = j->marker; j->marker = STBI__MARKER_none; return x; }
   x = stbi__get8(j->s);
   if (x != 0xff) return STBI__MARKER_none;
   while (x == 0xff)
      x = stbi__get8(j->s); // consume repeated 0xff fill bytes
   return x;
}

// in each scan, we'll have scan_n components, and the order
// of the components is specified by order[]
#define STBI__RESTART(x)     ((x) >= 0xd0 && (x) <= 0xd7)

// after a restart interval, stbi__jpeg_reset the entropy decoder and
// the dc prediction
static void stbi__jpeg_reset(stbi__jpeg *j)
{
   j->code_bits = 0;
   j->code_buffer = 0;
   j->nomore = 0;
   j->img_comp[0].dc_pred = j->img_comp[1].dc_pred = j->img_comp[2].dc_pred = j->img_comp[3].dc_pred = 0;
   j->marker = STBI__MARKER_none;
   j->todo = j->restart_interval ? j->restart_interval : 0x7fffffff;
   j->eob_run = 0;
   // no more than 1<<31 MCUs if no restart_interal? that's plenty safe,
   // since we don't even allow 1<<30 pixels
}

static int stbi__parse_entropy_coded_data(stbi__jpeg *z)
{
   stbi__jpeg_reset(z);
   if (!z->progressive) {
      if (z->scan_n == 1) {
         int i,j;
         STBI__SIMD_ALIGN(short, data[64]);
         int n = z->order[0];
         // non-interleaved data, we just need to process one block at a time,
         // in trivial scanline order
         // number of blocks to do just depends on how many actual "pixels" this
         // component has, independent of interleaved MCU blocking and such
         int w = (z->img_comp[n].x+7) >> 3;
         int h = (z->img_comp[n].y+7) >> 3;
         for (j=0; j < h; ++j) {
            for (i=0; i < w; ++i) {
               int ha = z->img_comp[n].ha;
               if (!stbi__jpeg_decode_block(z, data, z->huff_dc+z->img_comp[n].hd, z->huff_ac+ha, z->fast_ac[ha], n, z->dequant[z->img_comp[n].tq])) return 0;
               z->idct_block_kernel(z->img_comp[n].data+z->img_comp[n].w2*j*8+i*8, z->img_comp[n].w2, data);
               // every data block is an MCU, so countdown the restart interval
               if (--z->todo <= 0) {
                  if (z->code_bits < 24) stbi__grow_buffer_unsafe(z);
                  // if it's NOT a restart, then just bail, so we get corrupt data
                  // rather than no data
                  if (!STBI__RESTART(z->marker)) return 1;
                  stbi__jpeg_reset(z);
               }
            }
         }
         return 1;
      } else { // interleaved
         int i,j,k,x,y;
         STBI__SIMD_ALIGN(short, data[64]);
         for (j=0; j < z->img_mcu_y; ++j) {
            for (i=0; i < z->img_mcu_x; ++i) {
               // scan an interleaved mcu... process scan_n components in order
               for (k=0; k < z->scan_n; ++k) {
                  int n = z->order[k];
                  // scan out an mcu's worth of this component; that's just determined
                  // by the basic H and V specified for the component
                  for (y=0; y < z->img_comp[n].v; ++y) {
                     for (x=0; x < z->img_comp[n].h; ++x) {
                        int x2 = (i*z->img_comp[n].h + x)*8;
                        int y2 = (j*z->img_comp[n].v + y)*8;
                        int ha = z->img_comp[n].ha;
                        if (!stbi__jpeg_decode_block(z, data, z->huff_dc+z->img_comp[n].hd, z->huff_ac+ha, z->fast_ac[ha], n, z->dequant[z->img_comp[n].tq])) return 0;
                        z->idct_block_kernel(z->img_comp[n].data+z->img_comp[n].w2*y2+x2, z->img_comp[n].w2, data);
                     }
                  }
               }
               // after all interleaved components, that's an interleaved MCU,
               // so now count down the restart interval
               if (--z->todo <= 0) {
                  if (z->code_bits < 24) stbi__grow_buffer_unsafe(z);
                  if (!STBI__RESTART(z->marker)) return 1;
                  stbi__jpeg_reset(z);
               }
            }
         }
         return 1;
      }
   } else {
      if (z->scan_n == 1) {
         int i,j;
         int n = z->order[0];
         // non-interleaved data, we just need to process one block at a time,
         // in trivial scanline order
         // number of blocks to do just depends on how many actual "pixels" this
         // component has, independent of interleaved MCU blocking and such
         int w = (z->img_comp[n].x+7) >> 3;
         int h = (z->img_comp[n].y+7) >> 3;
         for (j=0; j < h; ++j) {
            for (i=0; i < w; ++i) {
               short *data = z->img_comp[n].coeff + 64 * (i + j * z->img_comp[n].coeff_w);
               // if we're out of data, just skip decoding this MCU
               // progressive coeffs got initialized at setup so this is fine
               if (!z->nomore) {
                  if (z->spec_start == 0) {
                     if (!stbi__jpeg_decode_block_prog_dc(z, data, &z->huff_dc[z->img_comp[n].hd], n))
                        return 0;
                  } else {
                     int ha = z->img_comp[n].ha;
                     if (!stbi__jpeg_decode_block_prog_ac(z, data, &z->huff_ac[ha], z->fast_ac[ha]))
                        return 0;
                  }
               }
               // every data block is an MCU, so countdown the restart interval
               if (--z->todo <= 0) {
                  if (z->code_bits < 24) stbi__grow_buffer_unsafe(z);
                  if (!STBI__RESTART(z->marker)) return 1;
                  stbi__jpeg_reset(z);
               }
            }
         }
         return 1;
      } else { // interleaved
         int i,j,k,x,y;
         for (j=0; j < z->img_mcu_y; ++j) {
            for (i=0; i < z->img_mcu_x; ++i) {
               // scan an interleaved mcu... process scan_n components in order
               for (k=0; k < z->scan_n; ++k) {
                  int n = z->order[k];
                  // scan out an mcu's worth of this component; that's just determined
                  // by the basic H and V specified for the component
                  for (y=0; y < z->img_comp[n].v; ++y) {
                     for (x=0; x < z->img_comp[n].h; ++x) {
                        int x2 = (i*z->img_comp[n].h + x);
                        int y2 = (j*z->img_comp[n].v + y);
                        short *data = z->img_comp[n].coeff + 64 * (x2 + y2 * z->img_comp[n].coeff_w);
                        if (!stbi__jpeg_decode_block_prog_dc(z, data, &z->huff_dc[z->img_comp[n].hd], n))
                           return 0;
                     }
                  }
               }
               // after all interleaved components, that's an interleaved MCU,
               // so now count down the restart interval
               if (--z->todo <= 0) {
                  if (z->code_bits < 24) stbi__grow_buffer_unsafe(z);
                  if (!STBI__RESTART(z->marker)) return 1;
                  stbi__jpeg_reset(z);
               }
            }
         }
         return 1;
      }
   }
}

static void stbi__jpeg_dequantize(short *data, stbi__uint16 *dequant)
{
   int i;
   for (i=0; i < 64; ++i)
      data[i] *= dequant[i];
}

static void stbi__jpeg_finish(stbi__jpeg *z)
{
   if (z->progressive) {
      // dequantize and idct the data
      int i,j,n;
      for (n=0; n < z->s->img_n; ++n) {
         int w = (z->img_comp[n].x+7) >> 3;
         int h = (z->img_comp[n].y+7) >> 3;
         for (j=0; j < h; ++j) {
            for (i=0; i < w; ++i) {
               short *data = z->img_comp[n].coeff + 64 * (i + j * z->img_comp[n].coeff_w);
               stbi__jpeg_dequantize(data, z->dequant[z->img_comp[n].tq]);
               z->idct_block_kernel(z->img_comp[n].data+z->img_comp[n].w2*j*8+i*8, z->img_comp[n].w2, data);
            }
         }
      }
   }
}

static int stbi__process_marker(stbi__jpeg *z, int m)
{
   int L;
   switch (m) {
      case STBI__MARKER_none: // no marker found
         return stbi__err("expected marker","Corrupt JPEG");

      case 0xDD: // DRI - specify restart interval
         if (stbi__get16be(z->s) != 4) return stbi__err("bad DRI len","Corrupt JPEG");
         z->restart_interval = stbi__get16be(z->s);
         return 1;

      case 0xDB: // DQT - define quantization table
         L = stbi__get16be(z->s)-2;
         while (L > 0) {
            int q = stbi__get8(z->s);
            int p = q >> 4, sixteen = (p != 0);
            int t = q & 15,i;
            if (p != 0 && p != 1) return stbi__err("bad DQT type","Corrupt JPEG");
            if (t > 3) return stbi__err("bad DQT table","Corrupt JPEG");

            for (i=0; i < 64; ++i)
               z->dequant[t][stbi__jpeg_dezigzag[i]] = (stbi__uint16)(sixteen ? stbi__get16be(z->s) : stbi__get8(z->s));
            L -= (sixteen ? 129 : 65);
         }
         return L==0;

      case 0xC4: // DHT - define huffman table
         L = stbi__get16be(z->s)-2;
         while (L > 0) {
            stbi_uc *v;
            int sizes[16],i,n=0;
            int q = stbi__get8(z->s);
            int tc = q >> 4;
            int th = q & 15;
            if (tc > 1 || th > 3) return stbi__err("bad DHT header","Corrupt JPEG");
            for (i=0; i < 16; ++i) {
               sizes[i] = stbi__get8(z->s);
               n += sizes[i];
            }
            if(n > 256) return stbi__err("bad DHT header","Corrupt JPEG"); // Loop over i < n would write past end of values!
            L -= 17;
            if (tc == 0) {
               if (!stbi__build_huffman(z->huff_dc+th, sizes)) return 0;
               v = z->huff_dc[th].values;
            } else {
               if (!stbi__build_huffman(z->huff_ac+th, sizes)) return 0;
               v = z->huff_ac[th].values;
            }
            for (i=0; i < n; ++i)
               v[i] = stbi__get8(z->s);
            if (tc != 0)
               stbi__build_fast_ac(z->fast_ac[th], z->huff_ac + th);
            L -= n;
         }
         return L==0;
   }

   // check for comment block or APP blocks
   if ((m >= 0xE0 && m <= 0xEF) || m == 0xFE) {
      L = stbi__get16be(z->s);
      if (L < 2) {
         if (m == 0xFE)
            return stbi__err("bad COM len","Corrupt JPEG");
         else
            return stbi__err("bad APP len","Corrupt JPEG");
      }
      L -= 2;

      if (m == 0xE0 && L >= 5) { // JFIF APP0 segment
         static const unsigned char tag[5] = {'J','F','I','F','\0'};
         int ok = 1;
         int i;
         for (i=0; i < 5; ++i)
            if (stbi__get8(z->s) != tag[i])
               ok = 0;
         L -= 5;
         if (ok)
            z->jfif = 1;
      } else if (m == 0xEE && L >= 12) { // Adobe APP14 segment
         static const unsigned char tag[6] = {'A','d','o','b','e','\0'};
         int ok = 1;
         int i;
         for (i=0; i < 6; ++i)
            if (stbi__get8(z->s) != tag[i])
               ok = 0;
         L -= 6;
         if (ok) {
            stbi__get8(z->s); // version
            stbi__get16be(z->s); // flags0
            stbi__get16be(z->s); // flags1
            z->app14_color_transform = stbi__get8(z->s); // color transform
            L -= 6;
         }
      }

      stbi__skip(z->s, L);
      return 1;
   }

   return stbi__err("unknown marker","Corrupt JPEG");
}

// after we see SOS
static int stbi__process_scan_header(stbi__jpeg *z)
{
   int i;
   int Ls = stbi__get16be(z->s);
   z->scan_n = stbi__get8(z->s);
   if (z->scan_n < 1 || z->scan_n > 4 || z->scan_n > (int) z->s->img_n) return stbi__err("bad SOS component count","Corrupt JPEG");
   if (Ls != 6+2*z->scan_n) return stbi__err("bad SOS len","Corrupt JPEG");
   for (i=0; i < z->scan_n; ++i) {
      int id = stbi__get8(z->s), which;
      int q = stbi__get8(z->s);
      for (which = 0; which < z->s->img_n; ++which)
         if (z->img_comp[which].id == id)
            break;
      if (which == z->s->img_n) return 0; // no match
      z->img_comp[which].hd = q >> 4;   if (z->img_comp[which].hd > 3) return stbi__err("bad DC huff","Corrupt JPEG");
      z->img_comp[which].ha = q & 15;   if (z->img_comp[which].ha > 3) return stbi__err("bad AC huff","Corrupt JPEG");
      z->order[i] = which;
   }

   {
      int aa;
      z->spec_start = stbi__get8(z->s);
      z->spec_end   = stbi__get8(z->s); // should be 63, but might be 0
      aa = stbi__get8(z->s);
      z->succ_high = (aa >> 4);
      z->succ_low  = (aa & 15);
      if (z->progressive) {
         if (z->spec_start > 63 || z->spec_end > 63  || z->spec_start > z->spec_end || z->succ_high > 13 || z->succ_low > 13)
            return stbi__err("bad SOS", "Corrupt JPEG");
      } else {
         if (z->spec_start != 0) return stbi__err("bad SOS","Corrupt JPEG");
         if (z->succ_high != 0 || z->succ_low != 0) return stbi__err("bad SOS","Corrupt JPEG");
         z->spec_end = 63;
      }
   }

   return 1;
}

static int stbi__free_jpeg_components(stbi__jpeg *z, int ncomp, int why)
{
   int i;
   for (i=0; i < ncomp; ++i) {
      if (z->img_comp[i].raw_data) {
         STBI_FREE(z->img_comp[i].raw_data);
         z->img_comp[i].raw_data = NULL;
         z->img_comp[i].data = NULL;
      }
      if (z->img_comp[i].raw_coeff) {
         STBI_FREE(z->img_comp[i].raw_coeff);
         z->img_comp[i].raw_coeff = 0;
         z->img_comp[i].coeff = 0;
      }
      if (z->img_comp[i].linebuf) {
         STBI_FREE(z->img_comp[i].linebuf);
         z->img_comp[i].linebuf = NULL;
      }
   }
   return why;
}

static int stbi__process_frame_header(stbi__jpeg *z, int scan)
{
   stbi__context *s = z->s;
   int Lf,p,i,q, h_max=1,v_max=1,c;
   Lf = stbi__get16be(s);         if (Lf < 11) return stbi__err("bad SOF len","Corrupt JPEG"); // JPEG
   p  = stbi__get8(s);            if (p != 8) return stbi__err("only 8-bit","JPEG format not supported: 8-bit only"); // JPEG baseline
   s->img_y = stbi__get16be(s);   if (s->img_y == 0) return stbi__err("no header height", "JPEG format not supported: delayed height"); // Legal, but we don't handle it--but neither does IJG
   s->img_x = stbi__get16be(s);   if (s->img_x == 0) return stbi__err("0 width","Corrupt JPEG"); // JPEG requires
   if (s->img_y > STBI_MAX_DIMENSIONS) return stbi__err("too large","Very large image (corrupt?)");
   if (s->img_x > STBI_MAX_DIMENSIONS) return stbi__err("too large","Very large image (corrupt?)");
   c = stbi__get8(s);
   if (c != 3 && c != 1 && c != 4) return stbi__err("bad component count","Corrupt JPEG");
   s->img_n = c;
   for (i=0; i < c; ++i) {
      z->img_comp[i].data = NULL;
      z->img_comp[i].linebuf = NULL;
   }

   if (Lf != 8+3*s->img_n) return stbi__err("bad SOF len","Corrupt JPEG");

   z->rgb = 0;
   for (i=0; i < s->img_n; ++i) {
      static const unsigned char rgb[3] = { 'R', 'G', 'B' };
      z->img_comp[i].id = stbi__get8(s);
      if (s->img_n == 3 && z->img_comp[i].id == rgb[i])
         ++z->rgb;
      q = stbi__get8(s);
      z->img_comp[i].h = (q >> 4);  if (!z->img_comp[i].h || z->img_comp[i].h > 4) return stbi__err("bad H","Corrupt JPEG");
      z->img_comp[i].v = q & 15;    if (!z->img_comp[i].v || z->img_comp[i].v > 4) return stbi__err("bad V","Corrupt JPEG");
      z->img_comp[i].tq = stbi__get8(s);  if (z->img_comp[i].tq > 3) return stbi__err("bad TQ","Corrupt JPEG");
   }

   if (scan != STBI__SCAN_load) return 1;

   if (!stbi__mad3sizes_valid(s->img_x, s->img_y, s->img_n, 0)) return stbi__err("too large", "Image too large to decode");

   for (i=0; i < s->img_n; ++i) {
      if (z->img_comp[i].h > h_max) h_max = z->img_comp[i].h;
      if (z->img_comp[i].v > v_max) v_max = z->img_comp[i].v;
   }

   // check that plane subsampling factors are integer ratios; our resamplers can't deal with fractional ratios
   // and I've never seen a non-corrupted JPEG file actually use them
   for (i=0; i < s->img_n; ++i) {
      if (h_max % z->img_comp[i].h != 0) return stbi__err("bad H","Corrupt JPEG");
      if (v_max % z->img_comp[i].v != 0) return stbi__err("bad V","Corrupt JPEG");
   }

   // compute interleaved mcu info
   z->img_h_max = h_max;
   z->img_v_max = v_max;
   z->img_mcu_w = h_max * 8;
   z->img_mcu_h = v_max * 8;
   // these sizes can't be more than 17 bits
   z->img_mcu_x = (s->img_x + z->img_mcu_w-1) / z->img_mcu_w;
   z->img_mcu_y = (s->img_y + z->img_mcu_h-1) / z->img_mcu_h;

   for (i=0; i < s->img_n; ++i) {
      // number of effective pixels (e.g. for non-interleaved MCU)
      z->img_comp[i].x = (s->img_x * z->img_comp[i].h + h_max-1) / h_max;
      z->img_comp[i].y = (s->img_y * z->img_comp[i].v + v_max-1) / v_max;
      // to simplify generation, we'll allocate enough memory to decode
      // the bogus oversized data from using interleaved MCUs and their
      // big blocks (e.g. a 16x16 iMCU on an image of width 33); we won't
      // discard the extra data until colorspace conversion
      //
      // img_mcu_x, img_mcu_y: <=17 bits; comp[i].h and .v are <=4 (checked earlier)
      // so these muls can't overflow with 32-bit ints (which we require)
      z->img_comp[i].w2 = z->img_mcu_x * z->img_comp[i].h * 8;
      z->img_comp[i].h2 = z->img_mcu_y * z->img_comp[i].v * 8;
      z->img_comp[i].coeff = 0;
      z->img_comp[i].raw_coeff = 0;
      z->img_comp[i].linebuf = NULL;
      z->img_comp[i].raw_data = stbi__malloc_mad2(z->img_comp[i].w2, z->img_comp[i].h2, 15);
      if (z->img_comp[i].raw_data == NULL)
         return stbi__free_jpeg_components(z, i+1, stbi__err("outofmem", "Out of memory"));
      // align blocks for idct using mmx/sse
      z->img_comp[i].data = (stbi_uc*) (((size_t) z->img_comp[i].raw_data + 15) & ~15);
      if (z->progressive) {
         // w2, h2 are multiples of 8 (see above)
         z->img_comp[i].coeff_w = z->img_comp[i].w2 / 8;
         z->img_comp[i].coeff_h = z->img_comp[i].h2 / 8;
         z->img_comp[i].raw_coeff = stbi__malloc_mad3(z->img_comp[i].w2, z->img_comp[i].h2, sizeof(short), 15);
         if (z->img_comp[i].raw_coeff == NULL)
            return stbi__free_jpeg_components(z, i+1, stbi__err("outofmem", "Out of memory"));
         z->img_comp[i].coeff = (short*) (((size_t) z->img_comp[i].raw_coeff + 15) & ~15);
         // 0 all the coeffs now so they're guaranteed to be initialized
         memset(z->img_comp[i].coeff,0,z->img_comp[i].w2 * z->img_comp[i].h2 * sizeof(short));
      }
   }

   return 1;
}

// use comparisons since in some cases we handle more than one case (e.g. SOF)
#define stbi__DNL(x)         ((x) == 0xdc)
#define stbi__SOI(x)         ((x) == 0xd8)
#define stbi__EOI(x)         ((x) == 0xd9)
#define stbi__SOF(x)         ((x) == 0xc0 || (x) == 0xc1 || (x) == 0xc2)
#define stbi__SOS(x)         ((x) == 0xda)

#define stbi__SOF_progressive(x)   ((x) == 0xc2)

static int stbi__decode_jpeg_header(stbi__jpeg *z, int scan)
{
   int m;
   z->jfif = 0;
   z->app14_color_transform = -1; // valid values are 0,1,2
   z->marker = STBI__MARKER_none; // initialize cached marker to empty
   m = stbi__get_marker(z);
   if (!stbi__SOI(m)) return stbi__err("no SOI","Corrupt JPEG");
   if (scan == STBI__SCAN_type) return 1;
   m = stbi__get_marker(z);
   while (!stbi__SOF(m)) {
      if (!stbi__process_marker(z,m)) return 0;
      m = stbi__get_marker(z);
      while (m == STBI__MARKER_none) {
         // some files have extra padding after their blocks, so ok, we'll scan
         if (stbi__at_eof(z->s)) return stbi__err("no SOF", "Corrupt JPEG");
         m = stbi__get_marker(z);
      }
   }
   z->progressive = stbi__SOF_progressive(m);
   if (!stbi__process_frame_header(z, scan)) return 0;
   return 1;
}

static stbi_uc stbi__skip_jpeg_junk_at_end(stbi__jpeg *j)
{
   // some JPEGs have junk at end, skip over it but if we find what looks
   // like a valid marker, resume there
   while (!stbi__at_eof(j->s)) {
      stbi_uc x = stbi__get8(j->s);
      while (x == 0xff) { // might be a marker
         if (stbi__at_eof(j->s)) return STBI__MARKER_none;
         x = stbi__get8(j->s);
         if (x != 0x00 && x != 0xff) {
            // not a stuffed zero or lead-in to another marker, looks
            // like an actual marker, return it
            return x;
         }
         // stuffed zero has x=0 now which ends the loop, meaning we go
         // back to regular scan loop.
         // repeated 0xff keeps trying to read the next byte of the marker.
      }
   }
   return STBI__MARKER_none;
}

// decode image to YCbCr format
static int stbi__decode_jpeg_image(stbi__jpeg *j)
{
   int m;
   int got_data = 0;
   for (m = 0; m < 4; m++) {
      j->img_comp[m].raw_data = NULL;
      j->img_comp[m].raw_coeff = NULL;
   }
   j->restart_interval = 0;
   if (!stbi__decode_jpeg_header(j, STBI__SCAN_load)) return 0;
   m = stbi__get_marker(j);
   while (!stbi__EOI(m)) {
      if (stbi__SOS(m)) {
         got_data = 1;
         if (!stbi__process_scan_header(j)) return 0;
         if (!stbi__parse_entropy_coded_data(j)) return 0;
         if (j->marker == STBI__MARKER_none ) {
            j->marker = stbi__skip_jpeg_junk_at_end(j);
            // if we reach eof without hitting a marker, stbi__get_marker() below will fail and we'll eventually return 0
         }
         m = stbi__get_marker(j);
         if (STBI__RESTART(m))
            m = stbi__get_marker(j);
      } else if (stbi__DNL(m)) {
         int Ld = stbi__get16be(j->s);
         stbi__uint32 NL = stbi__get16be(j->s);
         if (Ld != 4) return stbi__err("bad DNL len", "Corrupt JPEG");
         if (NL != j->s->img_y) return stbi__err("bad DNL height", "Corrupt JPEG");
         m = stbi__get_marker(j);
      } else {
         if (!stbi__process_marker(j, m)) return 0;
         m = stbi__get_marker(j);
      }
   }
   if (j->progressive)
      stbi__jpeg_finish(j);
   return got_data;
}

// static jfif-centered resampling (across block boundaries)

typedef stbi_uc *(*resample_row_func)(stbi_uc *out, stbi_uc *in0, stbi_uc *in1,
                                    int w, int hs);

#define stbi__div4(x) ((stbi_uc) ((x) >> 2))

static stbi_uc *resample_row_1(stbi_uc *out, stbi_uc *in_near, stbi_uc *in_far, int w, int hs)
{
   STBI_NOTUSED(out);
   STBI_NOTUSED(in_far);
   STBI_NOTUSED(w);
   STBI_NOTUSED(hs);
   return in_near;
}

static stbi_uc* stbi__resample_row_v_2(stbi_uc *out, stbi_uc *in_near, stbi_uc *in_far, int w, int hs)
{
   // need to generate two samples vertically for every one in input
   int i;
   STBI_NOTUSED(hs);
   for (i=0; i < w; ++i)
      out[i] = stbi__div4(3*in_near[i] + in_far[i] + 2);
   return out;
}

static stbi_uc*  stbi__resample_row_h_2(stbi_uc *out, stbi_uc *in_near, stbi_uc *in_far, int w, int hs)
{
   // need to generate two samples horizontally for every one in input
   int i;
   stbi_uc *input = in_near;

   if (w == 1) {
      // if only one sample, can't do any interpolation
      out[0] = out[1] = input[0];
      return out;
   }

   out[0] = input[0];
   out[1] = stbi__div4(input[0]*3 + input[1] + 2);
   for (i=1; i < w-1; ++i) {
      int n = 3*input[i]+2;
      out[i*2+0] = stbi__div4(n+input[i-1]);
      out[i*2+1] = stbi__div4(n+input[i+1]);
   }
   out[i*2+0] = stbi__div4(input[w-2]*3 + input[w-1] + 2);
   out[i*2+1] = input[w-1];

   STBI_NOTUSED(in_far);
   STBI_NOTUSED(hs);

   return out;
}

#define stbi__div16(x) ((stbi_uc) ((x) >> 4))

static stbi_uc *stbi__resample_row_hv_2(stbi_uc *out, stbi_uc *in_near, stbi_uc *in_far, int w, int hs)
{
   // need to generate 2x2 samples for every one in input
   int i,t0,t1;
   if (w == 1) {
      out[0] = out[1] = stbi__div4(3*in_near[0] + in_far[0] + 2);
      return out;
   }

   t1 = 3*in_near[0] + in_far[0];
   out[0] = stbi__div4(t1+2);
   for (i=1; i < w; ++i) {
      t0 = t1;
      t1 = 3*in_near[i]+in_far[i];
      out[i*2-1] = stbi__div16(3*t0 + t1 + 8);
      out[i*2  ] = stbi__div16(3*t1 + t0 + 8);
   }
   out[w*2-1] = stbi__div4(t1+2);

   STBI_NOTUSED(hs);

   return out;
}

#if defined(STBI__SSE2) || defined(STBI_NEON)
static stbi_uc *stbi__resample_row_hv_2_simd(stbi_uc *out, stbi_uc *in_near, stbi_uc *in_far, int w, int hs)
{
   // need to generate 2x2 samples for every one in input
   int i=0,t0,t1;

   if (w == 1) {
      out[0] = out[1] = stbi__div4(3*in_near[0] + in_far[0] + 2);
      return out;
   }

   t1 = 3*in_near[0] + in_far[0];
   // process groups of 8 pixels for as long as we can.
   // note we can't handle the last pixel in a row in this loop
   // because we need to handle the filter boundary conditions.
   for (; i < ((w-1) & ~7); i += 8) {
#if defined(STBI__SSE2)
      // load and perform the vertical filtering pass
      // this uses 3*x + y = 4*x + (y - x)
      __m128i zero  = _mm_setzero_si128();
      __m128i farb  = _mm_loadl_epi64((__m128i *) (in_far + i));
      __m128i nearb = _mm_loadl_epi64((__m128i *) (in_near + i));
      __m128i farw  = _mm_unpacklo_epi8(farb, zero);
      __m128i nearw = _mm_unpacklo_epi8(nearb, zero);
      __m128i diff  = _mm_sub_epi16(farw, nearw);
      __m128i nears = _mm_slli_epi16(nearw, 2);
      __m128i curr  = _mm_add_epi16(nears, diff); // current row

      // horizontal filter works the same based on shifted vers of current
      // row. "prev" is current row shifted right by 1 pixel; we need to
      // insert the previous pixel value (from t1).
      // "next" is current row shifted left by 1 pixel, with first pixel
      // of next block of 8 pixels added in.
      __m128i prv0 = _mm_slli_si128(curr, 2);
      __m128i nxt0 = _mm_srli_si128(curr, 2);
      __m128i prev = _mm_insert_epi16(prv0, t1, 0);
      __m128i next = _mm_insert_epi16(nxt0, 3*in_near[i+8] + in_far[i+8], 7);

      // horizontal filter, polyphase implementation since it's convenient:
      // even pixels = 3*cur + prev = cur*4 + (prev - cur)
      // odd  pixels = 3*cur + next = cur*4 + (next - cur)
      // note the shared term.
      __m128i bias  = _mm_set1_epi16(8);
      __m128i curs = _mm_slli_epi16(curr, 2);
      __m128i prvd = _mm_sub_epi16(prev, curr);
      __m128i nxtd = _mm_sub_epi16(next, curr);
      __m128i curb = _mm_add_epi16(curs, bias);
      __m128i even = _mm_add_epi16(prvd, curb);
      __m128i odd  = _mm_add_epi16(nxtd, curb);

      // interleave even and odd pixels, then undo scaling.
      __m128i int0 = _mm_unpacklo_epi16(even, odd);
      __m128i int1 = _mm_unpackhi_epi16(even, odd);
      __m128i de0  = _mm_srli_epi16(int0, 4);
      __m128i de1  = _mm_srli_epi16(int1, 4);

      // pack and write output
      __m128i outv = _mm_packus_epi16(de0, de1);
      _mm_storeu_si128((__m128i *) (out + i*2), outv);
#elif defined(STBI_NEON)
      // load and perform the vertical filtering pass
      // this uses 3*x + y = 4*x + (y - x)
      uint8x8_t farb  = vld1_u8(in_far + i);
      uint8x8_t nearb = vld1_u8(in_near + i);
      int16x8_t diff  = vreinterpretq_s16_u16(vsubl_u8(farb, nearb));
      int16x8_t nears = vreinterpretq_s16_u16(vshll_n_u8(nearb, 2));
      int16x8_t curr  = vaddq_s16(nears, diff); // current row

      // horizontal filter works the same based on shifted vers of current
      // row. "prev" is current row shifted right by 1 pixel; we need to
      // insert the previous pixel value (from t1).
      // "next" is current row shifted left by 1 pixel, with first pixel
      // of next block of 8 pixels added in.
      int16x8_t prv0 = vextq_s16(curr, curr, 7);
      int16x8_t nxt0 = vextq_s16(curr, curr, 1);
      int16x8_t prev = vsetq_lane_s16(t1, prv0, 0);
      int16x8_t next = vsetq_lane_s16(3*in_near[i+8] + in_far[i+8], nxt0, 7);

      // horizontal filter, polyphase implementation since it's convenient:
      // even pixels = 3*cur + prev = cur*4 + (prev - cur)
      // odd  pixels = 3*cur + next = cur*4 + (next - cur)
      // note the shared term.
      int16x8_t curs = vshlq_n_s16(curr, 2);
      int16x8_t prvd = vsubq_s16(prev, curr);
      int16x8_t nxtd = vsubq_s16(next, curr);
      int16x8_t even = vaddq_s16(curs, prvd);
      int16x8_t odd  = vaddq_s16(curs, nxtd);

      // undo scaling and round, then store with even/odd phases interleaved
      uint8x8x2_t o;
      o.val[0] = vqrshrun_n_s16(even, 4);
      o.val[1] = vqrshrun_n_s16(odd,  4);
      vst2_u8(out + i*2, o);
#endif

      // "previous" value for next iter
      t1 = 3*in_near[i+7] + in_far[i+7];
   }

   t0 = t1;
   t1 = 3*in_near[i] + in_far[i];
   out[i*2] = stbi__div16(3*t1 + t0 + 8);

   for (++i; i < w; ++i) {
      t0 = t1;
      t1 = 3*in_near[i]+in_far[i];
      out[i*2-1] = stbi__div16(3*t0 + t1 + 8);
      out[i*2  ] = stbi__div16(3*t1 + t0 + 8);
   }
   out[w*2-1] = stbi__div4(t1+2);

   STBI_NOTUSED(hs);

   return out;
}
#endif

static stbi_uc *stbi__resample_row_generic(stbi_uc *out, stbi_uc *in_near, stbi_uc *in_far, int w, int hs)
{
   // resample with nearest-neighbor
   int i,j;
   STBI_NOTUSED(in_far);
   for (i=0; i < w; ++i)
      for (j=0; j < hs; ++j)
         out[i*hs+j] = in_near[i];
   return out;
}

// this is a reduced-precision calculation of YCbCr-to-RGB introduced
// to make sure the code produces the same results in both SIMD and scalar
#define stbi__float2fixed(x)  (((int) ((x) * 4096.0f + 0.5f)) << 8)
static void stbi__YCbCr_to_RGB_row(stbi_uc *out, const stbi_uc *y, const stbi_uc *pcb, const stbi_uc *pcr, int count, int step)
{
   int i;
   for (i=0; i < count; ++i) {
      int y_fixed = (y[i] << 20) + (1<<19); // rounding
      int r,g,b;
      int cr = pcr[i] - 128;
      int cb = pcb[i] - 128;
      r = y_fixed +  cr* stbi__float2fixed(1.40200f);
      g = y_fixed + (cr*-stbi__float2fixed(0.71414f)) + ((cb*-stbi__float2fixed(0.34414f)) & 0xffff0000);
      b = y_fixed                                     +   cb* stbi__float2fixed(1.77200f);
      r >>= 20;
      g >>= 20;
      b >>= 20;
      if ((unsigned) r > 255) { if (r < 0) r = 0; else r = 255; }
      if ((unsigned) g > 255) { if (g < 0) g = 0; else g = 255; }
      if ((unsigned) b > 255) { if (b < 0) b = 0; else b = 255; }
      out[0] = (stbi_uc)r;
      out[1] = (stbi_uc)g;
      out[2] = (stbi_uc)b;
      out[3] = 255;
      out += step;
   }
}

#if defined(STBI__SSE2) || defined(STBI_NEON)
static void stbi__YCbCr_to_RGB_simd(stbi_uc *out, stbi_uc const *y, stbi_uc const *pcb, stbi_uc const *pcr, int count, int step)
{
   int i = 0;

#ifdef STBI__SSE2
   // step == 3 is pretty ugly on the final interleave, and i'm not convinced
   // it's useful in practice (you wouldn't use it for textures, for example).
   // so just accelerate step == 4 case.
   if (step == 4) {
      // this is a fairly straightforward implementation and not super-optimized.
      __m128i signflip  = _mm_set1_epi8(-0x80);
      __m128i cr_const0 = _mm_set1_epi16(   (short) ( 1.40200f*4096.0f+0.5f));
      __m128i cr_const1 = _mm_set1_epi16( - (short) ( 0.71414f*4096.0f+0.5f));
      __m128i cb_const0 = _mm_set1_epi16( - (short) ( 0.34414f*4096.0f+0.5f));
      __m128i cb_const1 = _mm_set1_epi16(   (short) ( 1.77200f*4096.0f+0.5f));
      __m128i y_bias = _mm_set1_epi8((char) (unsigned char) 128);
      __m128i xw = _mm_set1_epi16(255); // alpha channel

      for (; i+7 < count; i += 8) {
         // load
         __m128i y_bytes = _mm_loadl_epi64((__m128i *) (y+i));
         __m128i cr_bytes = _mm_loadl_epi64((__m128i *) (pcr+i));
         __m128i cb_bytes = _mm_loadl_epi64((__m128i *) (pcb+i));
         __m128i cr_biased = _mm_xor_si128(cr_bytes, signflip); // -128
         __m128i cb_biased = _mm_xor_si128(cb_bytes, signflip); // -128

         // unpack to short (and left-shift cr, cb by 8)
         __m128i yw  = _mm_unpacklo_epi8(y_bias, y_bytes);
         __m128i crw = _mm_unpacklo_epi8(_mm_setzero_si128(), cr_biased);
         __m128i cbw = _mm_unpacklo_epi8(_mm_setzero_si128(), cb_biased);

         // color transform
         __m128i yws = _mm_srli_epi16(yw, 4);
         __m128i cr0 = _mm_mulhi_epi16(cr_const0, crw);
         __m128i cb0 = _mm_mulhi_epi16(cb_const0, cbw);
         __m128i cb1 = _mm_mulhi_epi16(cbw, cb_const1);
         __m128i cr1 = _mm_mulhi_epi16(crw, cr_const1);
         __m128i rws = _mm_add_epi16(cr0, yws);
         __m128i gwt = _mm_add_epi16(cb0, yws);
         __m128i bws = _mm_add_epi16(yws, cb1);
         __m128i gws = _mm_add_epi16(gwt, cr1);

         // descale
         __m128i rw = _mm_srai_epi16(rws, 4);
         __m128i bw = _mm_srai_epi16(bws, 4);
         __m128i gw = _mm_srai_epi16(gws, 4);

         // back to byte, set up for transpose
         __m128i brb = _mm_packus_epi16(rw, bw);
         __m128i gxb = _mm_packus_epi16(gw, xw);

         // transpose to interleave channels
         __m128i t0 = _mm_unpacklo_epi8(brb, gxb);
         __m128i t1 = _mm_unpackhi_epi8(brb, gxb);
         __m128i o0 = _mm_unpacklo_epi16(t0, t1);
         __m128i o1 = _mm_unpackhi_epi16(t0, t1);

         // store
         _mm_storeu_si128((__m128i *) (out + 0), o0);
         _mm_storeu_si128((__m128i *) (out + 16), o1);
         out += 32;
      }
   }
#endif

#ifdef STBI_NEON
   // in this version, step=3 support would be easy to add. but is there demand?
   if (step == 4) {
      // this is a fairly straightforward implementation and not super-optimized.
      uint8x8_t signflip = vdup_n_u8(0x80);
      int16x8_t cr_const0 = vdupq_n_s16(   (short) ( 1.40200f*4096.0f+0.5f));
      int16x8_t cr_const1 = vdupq_n_s16( - (short) ( 0.71414f*4096.0f+0.5f));
      int16x8_t cb_const0 = vdupq_n_s16( - (short) ( 0.34414f*4096.0f+0.5f));
      int16x8_t cb_const1 = vdupq_n_s16(   (short) ( 1.77200f*4096.0f+0.5f));

      for (; i+7 < count; i += 8) {
         // load
         uint8x8_t y_bytes  = vld1_u8(y + i);
         uint8x8_t cr_bytes = vld1_u8(pcr + i);
         uint8x8_t cb_bytes = vld1_u8(pcb + i);
         int8x8_t cr_biased = vreinterpret_s8_u8(vsub_u8(cr_bytes, signflip));
         int8x8_t cb_biased = vreinterpret_s8_u8(vsub_u8(cb_bytes, signflip));

         // expand to s16
         int16x8_t yws = vreinterpretq_s16_u16(vshll_n_u8(y_bytes, 4));
         int16x8_t crw = vshll_n_s8(cr_biased, 7);
         int16x8_t cbw = vshll_n_s8(cb_biased, 7);

         // color transform
         int16x8_t cr0 = vqdmulhq_s16(crw, cr_const0);
         int16x8_t cb0 = vqdmulhq_s16(cbw, cb_const0);
         int16x8_t cr1 = vqdmulhq_s16(crw, cr_const1);
         int16x8_t cb1 = vqdmulhq_s16(cbw, cb_const1);
         int16x8_t rws = vaddq_s16(yws, cr0);
         int16x8_t gws = vaddq_s16(vaddq_s16(yws, cb0), cr1);
         int16x8_t bws = vaddq_s16(yws, cb1);

         // undo scaling, round, convert to byte
         uint8x8x4_t o;
         o.val[0] = vqrshrun_n_s16(rws, 4);
         o.val[1] = vqrshrun_n_s16(gws, 4);
         o.val[2] = vqrshrun_n_s16(bws, 4);
         o.val[3] = vdup_n_u8(255);

         // store, interleaving r/g/b/a
         vst4_u8(out, o);
         out += 8*4;
      }
   }
#endif

   for (; i < count; ++i) {
      int y_fixed = (y[i] << 20) + (1<<19); // rounding
      int r,g,b;
      int cr = pcr[i] - 128;
      int cb = pcb[i] - 128;
      r = y_fixed + cr* stbi__float2fixed(1.40200f);
      g = y_fixed + cr*-stbi__float2fixed(0.71414f) + ((cb*-stbi__float2fixed(0.34414f)) & 0xffff0000);
      b = y_fixed                                   +   cb* stbi__float2fixed(1.77200f);
      r >>= 20;
      g >>= 20;
      b >>= 20;
      if ((unsigned) r > 255) { if (r < 0) r = 0; else r = 255; }
      if ((unsigned) g > 255) { if (g < 0) g = 0; else g = 255; }
      if ((unsigned) b > 255) { if (b < 0) b = 0; else b = 255; }
      out[0] = (stbi_uc)r;
      out[1] = (stbi_uc)g;
      out[2] = (stbi_uc)b;
      out[3] = 255;
      out += step;
   }
}
#endif

// set up the kernels
static void stbi__setup_jpeg(stbi__jpeg *j)
{
   j->idct_block_kernel = stbi__idct_block;
   j->YCbCr_to_RGB_kernel = stbi__YCbCr_to_RGB_row;
   j->resample_row_hv_2_kernel = stbi__resample_row_hv_2;

#ifdef STBI__SSE2
   if (stbi__sse2_available()) {
      j->idct_block_kernel = stbi__idct_simd;
      j->YCbCr_to_RGB_kernel = stbi__YCbCr_to_RGB_simd;
      j->resample_row_hv_2_kernel = stbi__resample_row_hv_2_simd;
   }
#endif

#ifdef STBI_NEON
   j->idct_block_kernel = stbi__idct_simd;
   j->YCbCr_to_RGB_kernel = stbi__YCbCr_to_RGB_simd;
   j->resample_row_hv_2_kernel = stbi__resample_row_hv_2_simd;
#endif
}

// clean up the temporary component buffers
static void stbi__cleanup_jpeg(stbi__jpeg *j)
{
   stbi__free_jpeg_components(j, j->s->img_n, 0);
}

typedef struct
{
   resample_row_func resample;
   stbi_uc *line0,*line1;
   int hs,vs;   // expansion factor in each axis
   int w_lores; // horizontal pixels pre-expansion
   int ystep;   // how far through vertical expansion we are
   int ypos;    // which pre-expansion row we're on
} stbi__resample;

// fast 0..255 * 0..255 => 0..255 rounded multiplication
static stbi_uc stbi__blinn_8x8(stbi_uc x, stbi_uc y)
{
   unsigned int t = x*y + 128;
   return (stbi_uc) ((t + (t >>8)) >> 8);
}

static stbi_uc *load_jpeg_image(stbi__jpeg *z, int *out_x, int *out_y, int *comp, int req_comp)
{
   int n, decode_n, is_rgb;
   z->s->img_n = 0; // make stbi__cleanup_jpeg safe

   // validate req_comp
   if (req_comp < 0 || req_comp > 4) return stbi__errpuc("bad req_comp", "Internal error");

   // load a jpeg image from whichever source, but leave in YCbCr format
   if (!stbi__decode_jpeg_image(z)) { stbi__cleanup_jpeg(z); return NULL; }

   // determine actual number of components to generate
   n = req_comp ? req_comp : z->s->img_n >= 3 ? 3 : 1;

   is_rgb = z->s->img_n == 3 && (z->rgb == 3 || (z->app14_color_transform == 0 && !z->jfif));

   if (z->s->img_n == 3 && n < 3 && !is_rgb)
      decode_n = 1;
   else
      decode_n = z->s->img_n;

   // nothing to do if no components requested; check this now to avoid
   // accessing uninitialized coutput[0] later
   if (decode_n <= 0) { stbi__cleanup_jpeg(z); return NULL; }

   // resample and color-convert
   {
      int k;
      unsigned int i,j;
      stbi_uc *output;
      stbi_uc *coutput[4] = { NULL, NULL, NULL, NULL };

      stbi__resample res_comp[4];

      for (k=0; k < decode_n; ++k) {
         stbi__resample *r = &res_comp[k];

         // allocate line buffer big enough for upsampling off the edges
         // with upsample factor of 4
         z->img_comp[k].linebuf = (stbi_uc *) stbi__malloc(z->s->img_x + 3);
         if (!z->img_comp[k].linebuf) { stbi__cleanup_jpeg(z); return stbi__errpuc("outofmem", "Out of memory"); }

         r->hs      = z->img_h_max / z->img_comp[k].h;
         r->vs      = z->img_v_max / z->img_comp[k].v;
         r->ystep   = r->vs >> 1;
         r->w_lores = (z->s->img_x + r->hs-1) / r->hs;
         r->ypos    = 0;
         r->line0   = r->line1 = z->img_comp[k].data;

         if      (r->hs == 1 && r->vs == 1) r->resample = resample_row_1;
         else if (r->hs == 1 && r->vs == 2) r->resample = stbi__resample_row_v_2;
         else if (r->hs == 2 && r->vs == 1) r->resample = stbi__resample_row_h_2;
         else if (r->hs == 2 && r->vs == 2) r->resample = z->resample_row_hv_2_kernel;
         else                               r->resample = stbi__resample_row_generic;
      }

      // can't error after this so, this is safe
      output = (stbi_uc *) stbi__malloc_mad3(n, z->s->img_x, z->s->img_y, 1);
      if (!output) { stbi__cleanup_jpeg(z); return stbi__errpuc("outofmem", "Out of memory"); }

      // now go ahead and resample
      for (j=0; j < z->s->img_y; ++j) {
         stbi_uc *out = output + n * z->s->img_x * j;
         for (k=0; k < decode_n; ++k) {
            stbi__resample *r = &res_comp[k];
            int y_bot = r->ystep >= (r->vs >> 1);
            coutput[k] = r->resample(z->img_comp[k].linebuf,
                                     y_bot ? r->line1 : r->line0,
                                     y_bot ? r->line0 : r->line1,
                                     r->w_lores, r->hs);
            if (++r->ystep >= r->vs) {
               r->ystep = 0;
               r->line0 = r->line1;
               if (++r->ypos < z->img_comp[k].y)
                  r->line1 += z->img_comp[k].w2;
            }
         }
         if (n >= 3) {
            stbi_uc *y = coutput[0];
            if (z->s->img_n == 3) {
               if (is_rgb) {
                  for (i=0; i < z->s->img_x; ++i) {
                     out[0] = y[i];
                     out[1] = coutput[1][i];
                     out[2] = coutput[2][i];
                     out[3] = 255;
                     out += n;
                  }
               } else {
                  z->YCbCr_to_RGB_kernel(out, y, coutput[1], coutput[2], z->s->img_x, n);
               }
            } else if (z->s->img_n == 4) {
               if (z->app14_color_transform == 0) { // CMYK
                  for (i=0; i < z->s->img_x; ++i) {
                     stbi_uc m = coutput[3][i];
                     out[0] = stbi__blinn_8x8(coutput[0][i], m);
                     out[1] = stbi__blinn_8x8(coutput[1][i], m);
                     out[2] = stbi__blinn_8x8(coutput[2][i], m);
                     out[3] = 255;
                     out += n;
                  }
               } else if (z->app14_color_transform == 2) { // YCCK
                  z->YCbCr_to_RGB_kernel(out, y, coutput[1], coutput[2], z->s->img_x, n);
                  for (i=0; i < z->s->img_x; ++i) {
                     stbi_uc m = coutput[3][i];
                     out[0] = stbi__blinn_8x8(255 - out[0], m);
                     out[1] = stbi__blinn_8x8(255 - out[1], m);
                     out[2] = stbi__blinn_8x8(255 - out[2], m);
                     out += n;
                  }
               } else { // YCbCr + alpha?  Ignore the fourth channel for now
                  z->YCbCr_to_RGB_kernel(out, y, coutput[1], coutput[2], z->s->img_x, n);
               }
            } else
               for (i=0; i < z->s->img_x; ++i) {
                  out[0] = out[1] = out[2] = y[i];
                  out[3] = 255; // not used if n==3
                  out += n;
               }
         } else {
            if (is_rgb) {
               if (n == 1)
                  for (i=0; i < z->s->img_x; ++i)
                     *out++ = stbi__compute_y(coutput[0][i], coutput[1][i], coutput[2][i]);
               else {
                  for (i=0; i < z->s->img_x; ++i, out += 2) {
                     out[0] = stbi__compute_y(coutput[0][i], coutput[1][i], coutput[2][i]);
                     out[1] = 255;
                  }
               }
            } else if (z->s->img_n == 4 && z->app14_color_transform == 0) {
               for (i=0; i < z->s->img_x; ++i) {
                  stbi_uc m = coutput[3][i];
                  stbi_uc r = stbi__blinn_8x8(coutput[0][i], m);
                  stbi_uc g = stbi__blinn_8x8(coutput[1][i], m);
                  stbi_uc b = stbi__blinn_8x8(coutput[2][i], m);
                  out[0] = stbi__compute_y(r, g, b);
                  out[1] = 255;
                  out += n;
               }
            } else if (z->s->img_n == 4 && z->app14_color_transform == 2) {
               for (i=0; i < z->s->img_x; ++i) {
                  out[0] = stbi__blinn_8x8(255 - coutput[0][i], coutput[3][i]);
                  out[1] = 255;
                  out += n;
               }
            } else {
               stbi_uc *y = coutput[0];
               if (n == 1)
                  for (i=0; i < z->s->img_x; ++i) out[i] = y[i];
               else
                  for (i=0; i < z->s->img_x; ++i) { *out++ = y[i]; *out++ = 255; }
            }
         }
      }
      stbi__cleanup_jpeg(z);
      *out_x = z->s->img_x;
      *out_y = z->s->img_y;
      if (comp) *comp = z->s->img_n >= 3 ? 3 : 1; // report original components, not output
      return output;
   }
}

static void *stbi__jpeg_load(stbi__context *s, int *x, int *y, int *comp, int req_comp, stbi__result_info *ri)
{
   unsigned char* result;
   stbi__jpeg* j = (stbi__jpeg*) stbi__malloc(sizeof(stbi__jpeg));
   if (!j) return stbi__errpuc("outofmem", "Out of memory");
   memset(j, 0, sizeof(stbi__jpeg));
   STBI_NOTUSED(ri);
   j->s = s;
   stbi__setup_jpeg(j);
   result = load_jpeg_image(j, x,y,comp,req_comp);
   STBI_FREE(j);
   return result;
}

static int stbi__jpeg_test(stbi__context *s)
{
   int r;
   stbi__jpeg* j = (stbi__jpeg*)stbi__malloc(sizeof(stbi__jpeg));
   if (!j) return stbi__err("outofmem", "Out of memory");
   memset(j, 0, sizeof(stbi__jpeg));
   j->s = s;
   stbi__setup_jpeg(j);
   r = stbi__decode_jpeg_header(j, STBI__SCAN_type);
   stbi__rewind(s);
   STBI_FREE(j);
   return r;
}

static int stbi__jpeg_info_raw(stbi__jpeg *j, int *x, int *y, int *comp)
{
   if (!stbi__decode_jpeg_header(j, STBI__SCAN_header)) {
      stbi__rewind( j->s );
      return 0;
   }
   if (x) *x = j->s->img_x;
   if (y) *y = j->s->img_y;
   if (comp) *comp = j->s->img_n >= 3 ? 3 : 1;
   return 1;
}

static int stbi__jpeg_info(stbi__context *s, stbi_info_res *res)
{
   int result;
   stbi__jpeg* j = (stbi__jpeg*) (stbi__malloc(sizeof(stbi__jpeg)));
   if (!j) return stbi__err("outofmem", "Out of memory");
   memset(j, 0, sizeof(stbi__jpeg));
   j->s = s;
   result = stbi__jpeg_info_raw(j, &res->x, &res->y, &res->comp);
   if (result) {
       res->type = STBI_type_jpeg;
   }
   STBI_FREE(j);
   return result;
}
#endif

// public domain zlib decode    v0.2  Sean Barrett 2006-11-18
//    simple implementation
//      - all input must be provided in an upfront buffer
//      - all output is written to a single output buffer (can malloc/realloc)
//    performance
//      - fast huffman

#ifndef STBI_NO_ZLIB

// fast-way is faster to check than jpeg huffman, but slow way is slower
#define STBI__ZFAST_BITS  9 // accelerate all cases in default tables
#define STBI__ZFAST_MASK  ((1 << STBI__ZFAST_BITS) - 1)
#define STBI__ZNSYMS 288 // number of symbols in literal/length alphabet

// zlib-style huffman encoding
// (jpegs packs from left, zlib from right, so can't share code)
typedef struct
{
   stbi__uint16 fast[1 << STBI__ZFAST_BITS];
   stbi__uint16 firstcode[16];
   int maxcode[17];
   stbi__uint16 firstsymbol[16];
   stbi_uc  size[STBI__ZNSYMS];
   stbi__uint16 value[STBI__ZNSYMS];
} stbi__zhuffman;

stbi_inline static int stbi__bitreverse16(int n)
{
  n = ((n & 0xAAAA) >>  1) | ((n & 0x5555) << 1);
  n = ((n & 0xCCCC) >>  2) | ((n & 0x3333) << 2);
  n = ((n & 0xF0F0) >>  4) | ((n & 0x0F0F) << 4);
  n = ((n & 0xFF00) >>  8) | ((n & 0x00FF) << 8);
  return n;
}

stbi_inline static int stbi__bit_reverse(int v, int bits)
{
   STBI_ASSERT(bits <= 16);
   // to bit reverse n bits, reverse 16 and shift
   // e.g. 11 bits, bit reverse and shift away 5
   return stbi__bitreverse16(v) >> (16-bits);
}

static int stbi__zbuild_huffman(stbi__zhuffman *z, const stbi_uc *sizelist, int num)
{
   int i,k=0;
   int code, next_code[16], sizes[17];

   // DEFLATE spec for generating codes
   memset(sizes, 0, sizeof(sizes));
   memset(z->fast, 0, sizeof(z->fast));
   for (i=0; i < num; ++i)
      ++sizes[sizelist[i]];
   sizes[0] = 0;
   for (i=1; i < 16; ++i)
      if (sizes[i] > (1 << i))
         return stbi__err("bad sizes", "Corrupt PNG");
   code = 0;
   for (i=1; i < 16; ++i) {
      next_code[i] = code;
      z->firstcode[i] = (stbi__uint16) code;
      z->firstsymbol[i] = (stbi__uint16) k;
      code = (code + sizes[i]);
      if (sizes[i])
         if (code-1 >= (1 << i)) return stbi__err("bad codelengths","Corrupt PNG");
      z->maxcode[i] = code << (16-i); // preshift for inner loop
      code <<= 1;
      k += sizes[i];
   }
   z->maxcode[16] = 0x10000; // sentinel
   for (i=0; i < num; ++i) {
      int s = sizelist[i];
      if (s) {
         int c = next_code[s] - z->firstcode[s] + z->firstsymbol[s];
         stbi__uint16 fastv = (stbi__uint16) ((s << 9) | i);
         z->size [c] = (stbi_uc     ) s;
         z->value[c] = (stbi__uint16) i;
         if (s <= STBI__ZFAST_BITS) {
            int j = stbi__bit_reverse(next_code[s],s);
            while (j < (1 << STBI__ZFAST_BITS)) {
               z->fast[j] = fastv;
               j += (1 << s);
            }
         }
         ++next_code[s];
      }
   }
   return 1;
}

// zlib-from-memory implementation for PNG reading
//    because PNG allows splitting the zlib stream arbitrarily,
//    and it's annoying structurally to have PNG call ZLIB call PNG,
//    we require PNG read all the IDATs and combine them into a single
//    memory buffer

typedef struct
{
   stbi_uc *zbuffer, *zbuffer_end;
   int num_bits;
   int hit_zeof_once;
   stbi__uint32 code_buffer;

   char *zout;
   char *zout_start;
   char *zout_end;
   int   z_expandable;

   stbi__zhuffman z_length, z_distance;
} stbi__zbuf;

stbi_inline static int stbi__zeof(stbi__zbuf *z)
{
   return (z->zbuffer >= z->zbuffer_end);
}

stbi_inline static stbi_uc stbi__zget8(stbi__zbuf *z)
{
   return stbi__zeof(z) ? 0 : *z->zbuffer++;
}

static void stbi__fill_bits(stbi__zbuf *z)
{
   do {
      if (z->code_buffer >= (1U << z->num_bits)) {
        z->zbuffer = z->zbuffer_end;  /* treat this as EOF so we fail. */
        return;
      }
      z->code_buffer |= (unsigned int) stbi__zget8(z) << z->num_bits;
      z->num_bits += 8;
   } while (z->num_bits <= 24);
}

stbi_inline static unsigned int stbi__zreceive(stbi__zbuf *z, int n)
{
   unsigned int k;
   if (z->num_bits < n) stbi__fill_bits(z);
   k = z->code_buffer & ((1 << n) - 1);
   z->code_buffer >>= n;
   z->num_bits -= n;
   return k;
}

static int stbi__zhuffman_decode_slowpath(stbi__zbuf *a, stbi__zhuffman *z)
{
   int b,s,k;
   // not resolved by fast table, so compute it the slow way
   // use jpeg approach, which requires MSbits at top
   k = stbi__bit_reverse(a->code_buffer, 16);
   for (s=STBI__ZFAST_BITS+1; ; ++s)
      if (k < z->maxcode[s])
         break;
   if (s >= 16) return -1; // invalid code!
   // code size is s, so:
   b = (k >> (16-s)) - z->firstcode[s] + z->firstsymbol[s];
   if (b >= STBI__ZNSYMS) return -1; // some data was corrupt somewhere!
   if (z->size[b] != s) return -1;  // was originally an assert, but report failure instead.
   a->code_buffer >>= s;
   a->num_bits -= s;
   return z->value[b];
}

stbi_inline static int stbi__zhuffman_decode(stbi__zbuf *a, stbi__zhuffman *z)
{
   int b,s;
   if (a->num_bits < 16) {
      if (stbi__zeof(a)) {
         if (!a->hit_zeof_once) {
            // This is the first time we hit eof, insert 16 extra padding btis
            // to allow us to keep going; if we actually consume any of them
            // though, that is invalid data. This is caught later.
            a->hit_zeof_once = 1;
            a->num_bits += 16; // add 16 implicit zero bits
         } else {
            // We already inserted our extra 16 padding bits and are again
            // out, this stream is actually prematurely terminated.
            return -1;
         }
      } else {
         stbi__fill_bits(a);
      }
   }
   b = z->fast[a->code_buffer & STBI__ZFAST_MASK];
   if (b) {
      s = b >> 9;
      a->code_buffer >>= s;
      a->num_bits -= s;
      return b & 511;
   }
   return stbi__zhuffman_decode_slowpath(a, z);
}

static int stbi__zexpand(stbi__zbuf *z, char *zout, int n)  // need to make room for n bytes
{
   char *q;
   unsigned int cur, limit, old_limit;
   z->zout = zout;
   if (!z->z_expandable) return stbi__err("output buffer limit","Corrupt PNG");
   cur   = (unsigned int) (z->zout - z->zout_start);
   limit = old_limit = (unsigned) (z->zout_end - z->zout_start);
   if (limit == 0) limit = 1;
   if (UINT_MAX - cur < (unsigned) n) return stbi__err("outofmem", "Out of memory");
   while (cur + n > limit) {
      if(limit > UINT_MAX / 2) return stbi__err("outofmem", "Out of memory");
      limit *= 2;
   }
   q = (char *) STBI_REALLOC_SIZED(z->zout_start, old_limit, limit);
   STBI_NOTUSED(old_limit);
   if (q == NULL) return stbi__err("outofmem", "Out of memory");
   z->zout_start = q;
   z->zout       = q + cur;
   z->zout_end   = q + limit;
   return 1;
}

static const int stbi__zlength_base[31] = {
   3,4,5,6,7,8,9,10,11,13,
   15,17,19,23,27,31,35,43,51,59,
   67,83,99,115,131,163,195,227,258,0,0 };

static const int stbi__zlength_extra[31]=
{ 0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,0,0,0 };

static const int stbi__zdist_base[32] = { 1,2,3,4,5,7,9,13,17,25,33,49,65,97,129,193,
257,385,513,769,1025,1537,2049,3073,4097,6145,8193,12289,16385,24577,0,0};

static const int stbi__zdist_extra[32] =
{ 0,0,0,0,1,1,2,2,3,3,4,4,5,5,6,6,7,7,8,8,9,9,10,10,11,11,12,12,13,13};

static int stbi__parse_huffman_block(stbi__zbuf *a)
{
   char *zout = a->zout;
   for(;;) {
      int z = stbi__zhuffman_decode(a, &a->z_length);
      if (z < 256) {
         if (z < 0) return stbi__err("bad huffman code","Corrupt PNG"); // error in huffman codes
         if (zout >= a->zout_end) {
            if (!stbi__zexpand(a, zout, 1)) return 0;
            zout = a->zout;
         }
         *zout++ = (char) z;
      } else {
         stbi_uc *p;
         int len,dist;
         if (z == 256) {
            a->zout = zout;
            if (a->hit_zeof_once && a->num_bits < 16) {
               // The first time we hit zeof, we inserted 16 extra zero bits into our bit
               // buffer so the decoder can just do its speculative decoding. But if we
               // actually consumed any of those bits (which is the case when num_bits < 16),
               // the stream actually read past the end so it is malformed.
               return stbi__err("unexpected end","Corrupt PNG");
            }
            return 1;
         }
         if (z >= 286) return stbi__err("bad huffman code","Corrupt PNG"); // per DEFLATE, length codes 286 and 287 must not appear in compressed data
         z -= 257;
         len = stbi__zlength_base[z];
         if (stbi__zlength_extra[z]) len += stbi__zreceive(a, stbi__zlength_extra[z]);
         z = stbi__zhuffman_decode(a, &a->z_distance);
         if (z < 0 || z >= 30) return stbi__err("bad huffman code","Corrupt PNG"); // per DEFLATE, distance codes 30 and 31 must not appear in compressed data
         dist = stbi__zdist_base[z];
         if (stbi__zdist_extra[z]) dist += stbi__zreceive(a, stbi__zdist_extra[z]);
         if (zout - a->zout_start < dist) return stbi__err("bad dist","Corrupt PNG");
         if (len > a->zout_end - zout) {
            if (!stbi__zexpand(a, zout, len)) return 0;
            zout = a->zout;
         }
         p = (stbi_uc *) (zout - dist);
         if (dist == 1) { // run of one byte; common in images.
            stbi_uc v = *p;
            if (len) { do *zout++ = v; while (--len); }
         } else {
            if (len) { do *zout++ = *p++; while (--len); }
         }
      }
   }
}

static int stbi__compute_huffman_codes(stbi__zbuf *a)
{
   static const stbi_uc length_dezigzag[19] = { 16,17,18,0,8,7,9,6,10,5,11,4,12,3,13,2,14,1,15 };
   stbi__zhuffman z_codelength;
   stbi_uc lencodes[286+32+137];//padding for maximum single op
   stbi_uc codelength_sizes[19];
   int i,n;

   int hlit  = stbi__zreceive(a,5) + 257;
   int hdist = stbi__zreceive(a,5) + 1;
   int hclen = stbi__zreceive(a,4) + 4;
   int ntot  = hlit + hdist;

   memset(codelength_sizes, 0, sizeof(codelength_sizes));
   for (i=0; i < hclen; ++i) {
      int s = stbi__zreceive(a,3);
      codelength_sizes[length_dezigzag[i]] = (stbi_uc) s;
   }
   if (!stbi__zbuild_huffman(&z_codelength, codelength_sizes, 19)) return 0;

   n = 0;
   while (n < ntot) {
      int c = stbi__zhuffman_decode(a, &z_codelength);
      if (c < 0 || c >= 19) return stbi__err("bad codelengths", "Corrupt PNG");
      if (c < 16)
         lencodes[n++] = (stbi_uc) c;
      else {
         stbi_uc fill = 0;
         if (c == 16) {
            c = stbi__zreceive(a,2)+3;
            if (n == 0) return stbi__err("bad codelengths", "Corrupt PNG");
            fill = lencodes[n-1];
         } else if (c == 17) {
            c = stbi__zreceive(a,3)+3;
         } else if (c == 18) {
            c = stbi__zreceive(a,7)+11;
         } else {
            return stbi__err("bad codelengths", "Corrupt PNG");
         }
         if (ntot - n < c) return stbi__err("bad codelengths", "Corrupt PNG");
         memset(lencodes+n, fill, c);
         n += c;
      }
   }
   if (n != ntot) return stbi__err("bad codelengths","Corrupt PNG");
   if (!stbi__zbuild_huffman(&a->z_length, lencodes, hlit)) return 0;
   if (!stbi__zbuild_huffman(&a->z_distance, lencodes+hlit, hdist)) return 0;
   return 1;
}

static int stbi__parse_uncompressed_block(stbi__zbuf *a)
{
   stbi_uc header[4];
   int len,nlen,k;
   if (a->num_bits & 7)
      stbi__zreceive(a, a->num_bits & 7); // discard
   // drain the bit-packed data into header
   k = 0;
   while (a->num_bits > 0) {
      header[k++] = (stbi_uc) (a->code_buffer & 255); // suppress MSVC run-time check
      a->code_buffer >>= 8;
      a->num_bits -= 8;
   }
   if (a->num_bits < 0) return stbi__err("zlib corrupt","Corrupt PNG");
   // now fill header the normal way
   while (k < 4)
      header[k++] = stbi__zget8(a);
   len  = header[1] * 256 + header[0];
   nlen = header[3] * 256 + header[2];
   if (nlen != (len ^ 0xffff)) return stbi__err("zlib corrupt","Corrupt PNG");
   if (a->zbuffer + len > a->zbuffer_end) return stbi__err("read past buffer","Corrupt PNG");
   if (a->zout + len > a->zout_end)
      if (!stbi__zexpand(a, a->zout, len)) return 0;
   memcpy(a->zout, a->zbuffer, len);
   a->zbuffer += len;
   a->zout += len;
   return 1;
}

static int stbi__parse_zlib_header(stbi__zbuf *a)
{
   int cmf   = stbi__zget8(a);
   int cm    = cmf & 15;
   /* int cinfo = cmf >> 4; */
   int flg   = stbi__zget8(a);
   if (stbi__zeof(a)) return stbi__err("bad zlib header","Corrupt PNG"); // zlib spec
   if ((cmf*256+flg) % 31 != 0) return stbi__err("bad zlib header","Corrupt PNG"); // zlib spec
   if (flg & 32) return stbi__err("no preset dict","Corrupt PNG"); // preset dictionary not allowed in png
   if (cm != 8) return stbi__err("bad compression","Corrupt PNG"); // DEFLATE required for png
   // window = 1 << (8 + cinfo)... but who cares, we fully buffer output
   return 1;
}

static const stbi_uc stbi__zdefault_length[STBI__ZNSYMS] =
{
   8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8, 8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,
   8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8, 8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,
   8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8, 8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,
   8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8, 8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,
   8,8,8,8,8,8,8,8,8,8,8,8,8,8,8,8, 9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,
   9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9, 9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,
   9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9, 9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,
   9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9, 9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,
   7,7,7,7,7,7,7,7,7,7,7,7,7,7,7,7, 7,7,7,7,7,7,7,7,8,8,8,8,8,8,8,8
};
static const stbi_uc stbi__zdefault_distance[32] =
{
   5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5,5
};
/*
Init algorithm:
{
   int i;   // use <= to match clearly with spec
   for (i=0; i <= 143; ++i)     stbi__zdefault_length[i]   = 8;
   for (   ; i <= 255; ++i)     stbi__zdefault_length[i]   = 9;
   for (   ; i <= 279; ++i)     stbi__zdefault_length[i]   = 7;
   for (   ; i <= 287; ++i)     stbi__zdefault_length[i]   = 8;

   for (i=0; i <=  31; ++i)     stbi__zdefault_distance[i] = 5;
}
*/

static int stbi__parse_zlib(stbi__zbuf *a, int parse_header)
{
   int final, type;
   if (parse_header)
      if (!stbi__parse_zlib_header(a)) return 0;
   a->num_bits = 0;
   a->code_buffer = 0;
   a->hit_zeof_once = 0;
   do {
      final = stbi__zreceive(a,1);
      type = stbi__zreceive(a,2);
      if (type == 0) {
         if (!stbi__parse_uncompressed_block(a)) return 0;
      } else if (type == 3) {
         return 0;
      } else {
         if (type == 1) {
            // use fixed code lengths
            if (!stbi__zbuild_huffman(&a->z_length  , stbi__zdefault_length  , STBI__ZNSYMS)) return 0;
            if (!stbi__zbuild_huffman(&a->z_distance, stbi__zdefault_distance,  32)) return 0;
         } else {
            if (!stbi__compute_huffman_codes(a)) return 0;
         }
         if (!stbi__parse_huffman_block(a)) return 0;
      }
   } while (!final);
   return 1;
}

static int stbi__do_zlib(stbi__zbuf *a, char *obuf, int olen, int exp, int parse_header)
{
   a->zout_start = obuf;
   a->zout       = obuf;
   a->zout_end   = obuf + olen;
   a->z_expandable = exp;

   return stbi__parse_zlib(a, parse_header);
}

STBIDEF char *stbi_zlib_decode_malloc_guesssize(const char *buffer, int len, int initial_size, int *outlen)
{
   stbi__zbuf a;
   char *p = (char *) stbi__malloc(initial_size);
   if (p == NULL) return NULL;
   a.zbuffer = (stbi_uc *) buffer;
   a.zbuffer_end = (stbi_uc *) buffer + len;
   if (stbi__do_zlib(&a, p, initial_size, 1, 1)) {
      if (outlen) *outlen = (int) (a.zout - a.zout_start);
      return a.zout_start;
   } else {
      STBI_FREE(a.zout_start);
      return NULL;
   }
}

STBIDEF char *stbi_zlib_decode_malloc(char const *buffer, int len, int *outlen)
{
   return stbi_zlib_decode_malloc_guesssize(buffer, len, 16384, outlen);
}

STBIDEF char *stbi_zlib_decode_malloc_guesssize_headerflag(const char *buffer, int len, int initial_size, int *outlen, int parse_header)
{
   stbi__zbuf a;
   char *p = (char *) stbi__malloc(initial_size);
   if (p == NULL) return NULL;
   a.zbuffer = (stbi_uc *) buffer;
   a.zbuffer_end = (stbi_uc *) buffer + len;
   if (stbi__do_zlib(&a, p, initial_size, 1, parse_header)) {
      if (outlen) *outlen = (int) (a.zout - a.zout_start);
      return a.zout_start;
   } else {
      STBI_FREE(a.zout_start);
      return NULL;
   }
}

STBIDEF int stbi_zlib_decode_buffer(char *obuffer, int olen, char const *ibuffer, int ilen)
{
   stbi__zbuf a;
   a.zbuffer = (stbi_uc *) ibuffer;
   a.zbuffer_end = (stbi_uc *) ibuffer + ilen;
   if (stbi__do_zlib(&a, obuffer, olen, 0, 1))
      return (int) (a.zout - a.zout_start);
   else
      return -1;
}

STBIDEF char *stbi_zlib_decode_noheader_malloc(char const *buffer, int len, int *outlen)
{
   stbi__zbuf a;
   char *p = (char *) stbi__malloc(16384);
   if (p == NULL) return NULL;
   a.zbuffer = (stbi_uc *) buffer;
   a.zbuffer_end = (stbi_uc *) buffer+len;
   if (stbi__do_zlib(&a, p, 16384, 1, 0)) {
      if (outlen) *outlen = (int) (a.zout - a.zout_start);
      return a.zout_start;
   } else {
      STBI_FREE(a.zout_start);
      return NULL;
   }
}

STBIDEF int stbi_zlib_decode_noheader_buffer(char *obuffer, int olen, const char *ibuffer, int ilen)
{
   stbi__zbuf a;
   a.zbuffer = (stbi_uc *) ibuffer;
   a.zbuffer_end = (stbi_uc *) ibuffer + ilen;
   if (stbi__do_zlib(&a, obuffer, olen, 0, 0))
      return (int) (a.zout - a.zout_start);
   else
      return -1;
}
#endif

// public domain "baseline" PNG decoder   v0.10  Sean Barrett 2006-11-18
//    simple implementation
//      - only 8-bit samples
//      - no CRC checking
//      - allocates lots of intermediate memory
//        - avoids problem of streaming data between subsystems
//        - avoids explicit window management
//    performance
//      - uses stb_zlib, a PD zlib implementation with fast huffman decoding

#ifndef STBI_NO_PNG
typedef struct
{
   stbi__uint32 length;
   stbi__uint32 type;
} stbi__pngchunk;

static stbi__pngchunk stbi__get_chunk_header(stbi__context *s)
{
   stbi__pngchunk c;
   c.length = stbi__get32be(s);
   c.type   = stbi__get32be(s);
   return c;
}

static int stbi__check_png_header(stbi__context *s)
{
   static const stbi_uc png_sig[8] = { 137,80,78,71,13,10,26,10 };
   int i;
   for (i=0; i < 8; ++i)
      if (stbi__get8(s) != png_sig[i]) return stbi__err("bad png sig","Not a PNG");
   return 1;
}

typedef struct
{
   stbi__context *s;
   stbi_uc *idata, *expanded, *out;
   int depth;
   int is_iphone;
} stbi__png;


enum {
   STBI__F_none=0,
   STBI__F_sub=1,
   STBI__F_up=2,
   STBI__F_avg=3,
   STBI__F_paeth=4,
   // synthetic filter used for first scanline to avoid needing a dummy row of 0s
   STBI__F_avg_first
};

static stbi_uc first_row_filter[5] =
{
   STBI__F_none,
   STBI__F_sub,
   STBI__F_none,
   STBI__F_avg_first,
   STBI__F_sub // Paeth with b=c=0 turns out to be equivalent to sub
};

static int stbi__paeth(int a, int b, int c)
{
   // This formulation looks very different from the reference in the PNG spec, but is
   // actually equivalent and has favorable data dependencies and admits straightforward
   // generation of branch-free code, which helps performance significantly.
   int thresh = c*3 - (a + b);
   int lo = a < b ? a : b;
   int hi = a < b ? b : a;
   int t0 = (hi <= thresh) ? lo : c;
   int t1 = (thresh <= lo) ? hi : t0;
   return t1;
}

static const stbi_uc stbi__depth_scale_table[9] = { 0, 0xff, 0x55, 0, 0x11, 0,0,0, 0x01 };

// adds an extra all-255 alpha channel
// dest == src is legal
// img_n must be 1 or 3
static void stbi__create_png_alpha_expand8(stbi_uc *dest, stbi_uc *src, stbi__uint32 x, int img_n)
{
   int i;
   // must process data backwards since we allow dest==src
   if (img_n == 1) {
      for (i=x-1; i >= 0; --i) {
         dest[i*2+1] = 255;
         dest[i*2+0] = src[i];
      }
   } else {
      STBI_ASSERT(img_n == 3);
      for (i=x-1; i >= 0; --i) {
         dest[i*4+3] = 255;
         dest[i*4+2] = src[i*3+2];
         dest[i*4+1] = src[i*3+1];
         dest[i*4+0] = src[i*3+0];
      }
   }
}

// create the png data from post-deflated data
static int stbi__create_png_image_raw(stbi__png *a, stbi_uc *raw, stbi__uint32 raw_len, int out_n, stbi__uint32 x, stbi__uint32 y, int depth, int color)
{
   int bytes = (depth == 16 ? 2 : 1);
   stbi__context *s = a->s;
   stbi__uint32 i,j,stride = x*out_n*bytes;
   stbi__uint32 img_len, img_width_bytes;
   stbi_uc *filter_buf;
   int all_ok = 1;
   int k;
   int img_n = s->img_n; // copy it into a local for later

   int output_bytes = out_n*bytes;
   int filter_bytes = img_n*bytes;
   int width = x;

   STBI_ASSERT(out_n == s->img_n || out_n == s->img_n+1);
   a->out = (stbi_uc *) stbi__malloc_mad3(x, y, output_bytes, 0); // extra bytes to write off the end into
   if (!a->out) return stbi__err("outofmem", "Out of memory");

   // note: error exits here don't need to clean up a->out individually,
   // stbi__do_png always does on error.
   if (!stbi__mad3sizes_valid(img_n, x, depth, 7)) return stbi__err("too large", "Corrupt PNG");
   img_width_bytes = (((img_n * x * depth) + 7) >> 3);
   if (!stbi__mad2sizes_valid(img_width_bytes, y, img_width_bytes)) return stbi__err("too large", "Corrupt PNG");
   img_len = (img_width_bytes + 1) * y;

   // we used to check for exact match between raw_len and img_len on non-interlaced PNGs,
   // but issue #276 reported a PNG in the wild that had extra data at the end (all zeros),
   // so just check for raw_len < img_len always.
   if (raw_len < img_len) return stbi__err("not enough pixels","Corrupt PNG");

   // Allocate two scan lines worth of filter workspace buffer.
   filter_buf = (stbi_uc *) stbi__malloc_mad2(img_width_bytes, 2, 0);
   if (!filter_buf) return stbi__err("outofmem", "Out of memory");

   // Filtering for low-bit-depth images
   if (depth < 8) {
      filter_bytes = 1;
      width = img_width_bytes;
   }

   for (j=0; j < y; ++j) {
      // cur/prior filter buffers alternate
      stbi_uc *cur = filter_buf + (j & 1)*img_width_bytes;
      stbi_uc *prior = filter_buf + (~j & 1)*img_width_bytes;
      stbi_uc *dest = a->out + stride*j;
      int nk = width * filter_bytes;
      int filter = *raw++;

      // check filter type
      if (filter > 4) {
         all_ok = stbi__err("invalid filter","Corrupt PNG");
         break;
      }

      // if first row, use special filter that doesn't sample previous row
      if (j == 0) filter = first_row_filter[filter];

      // perform actual filtering
      switch (filter) {
      case STBI__F_none:
         memcpy(cur, raw, nk);
         break;
      case STBI__F_sub:
         memcpy(cur, raw, filter_bytes);
         for (k = filter_bytes; k < nk; ++k)
            cur[k] = STBI__BYTECAST(raw[k] + cur[k-filter_bytes]);
         break;
      case STBI__F_up:
         for (k = 0; k < nk; ++k)
            cur[k] = STBI__BYTECAST(raw[k] + prior[k]);
         break;
      case STBI__F_avg:
         for (k = 0; k < filter_bytes; ++k)
            cur[k] = STBI__BYTECAST(raw[k] + (prior[k]>>1));
         for (k = filter_bytes; k < nk; ++k)
            cur[k] = STBI__BYTECAST(raw[k] + ((prior[k] + cur[k-filter_bytes])>>1));
         break;
      case STBI__F_paeth:
         for (k = 0; k < filter_bytes; ++k)
            cur[k] = STBI__BYTECAST(raw[k] + prior[k]); // prior[k] == stbi__paeth(0,prior[k],0)
         for (k = filter_bytes; k < nk; ++k)
            cur[k] = STBI__BYTECAST(raw[k] + stbi__paeth(cur[k-filter_bytes], prior[k], prior[k-filter_bytes]));
         break;
      case STBI__F_avg_first:
         memcpy(cur, raw, filter_bytes);
         for (k = filter_bytes; k < nk; ++k)
            cur[k] = STBI__BYTECAST(raw[k] + (cur[k-filter_bytes] >> 1));
         break;
      }

      raw += nk;

      // expand decoded bits in cur to dest, also adding an extra alpha channel if desired
      if (depth < 8) {
         stbi_uc scale = (color == 0) ? stbi__depth_scale_table[depth] : 1; // scale grayscale values to 0..255 range
         stbi_uc *in = cur;
         stbi_uc *out = dest;
         stbi_uc inb = 0;
         stbi__uint32 nsmp = x*img_n;

         // expand bits to bytes first
         if (depth == 4) {
            for (i=0; i < nsmp; ++i) {
               if ((i & 1) == 0) inb = *in++;
               *out++ = scale * (inb >> 4);
               inb <<= 4;
            }
         } else if (depth == 2) {
            for (i=0; i < nsmp; ++i) {
               if ((i & 3) == 0) inb = *in++;
               *out++ = scale * (inb >> 6);
               inb <<= 2;
            }
         } else {
            STBI_ASSERT(depth == 1);
            for (i=0; i < nsmp; ++i) {
               if ((i & 7) == 0) inb = *in++;
               *out++ = scale * (inb >> 7);
               inb <<= 1;
            }
         }

         // insert alpha=255 values if desired
         if (img_n != out_n)
            stbi__create_png_alpha_expand8(dest, dest, x, img_n);
      } else if (depth == 8) {
         if (img_n == out_n)
            memcpy(dest, cur, x*img_n);
         else
            stbi__create_png_alpha_expand8(dest, cur, x, img_n);
      } else if (depth == 16) {
         // convert the image data from big-endian to platform-native
         stbi__uint16 *dest16 = (stbi__uint16*)dest;
         stbi__uint32 nsmp = x*img_n;

         if (img_n == out_n) {
            for (i = 0; i < nsmp; ++i, ++dest16, cur += 2)
               *dest16 = (cur[0] << 8) | cur[1];
         } else {
            STBI_ASSERT(img_n+1 == out_n);
            if (img_n == 1) {
               for (i = 0; i < x; ++i, dest16 += 2, cur += 2) {
                  dest16[0] = (cur[0] << 8) | cur[1];
                  dest16[1] = 0xffff;
               }
            } else {
               STBI_ASSERT(img_n == 3);
               for (i = 0; i < x; ++i, dest16 += 4, cur += 6) {
                  dest16[0] = (cur[0] << 8) | cur[1];
                  dest16[1] = (cur[2] << 8) | cur[3];
                  dest16[2] = (cur[4] << 8) | cur[5];
                  dest16[3] = 0xffff;
               }
            }
         }
      }
   }

   STBI_FREE(filter_buf);
   if (!all_ok) return 0;

   return 1;
}

static int stbi__create_png_image(stbi__png *a, stbi_uc *image_data, stbi__uint32 image_data_len, int out_n, int depth, int color, int interlaced)
{
   int bytes = (depth == 16 ? 2 : 1);
   int out_bytes = out_n * bytes;
   stbi_uc *final;
   int p;
   if (!interlaced)
      return stbi__create_png_image_raw(a, image_data, image_data_len, out_n, a->s->img_x, a->s->img_y, depth, color);

   // de-interlacing
   final = (stbi_uc *) stbi__malloc_mad3(a->s->img_x, a->s->img_y, out_bytes, 0);
   if (!final) return stbi__err("outofmem", "Out of memory");
   for (p=0; p < 7; ++p) {
      int xorig[] = { 0,4,0,2,0,1,0 };
      int yorig[] = { 0,0,4,0,2,0,1 };
      int xspc[]  = { 8,8,4,4,2,2,1 };
      int yspc[]  = { 8,8,8,4,4,2,2 };
      int i,j,x,y;
      // pass1_x[4] = 0, pass1_x[5] = 1, pass1_x[12] = 1
      x = (a->s->img_x - xorig[p] + xspc[p]-1) / xspc[p];
      y = (a->s->img_y - yorig[p] + yspc[p]-1) / yspc[p];
      if (x && y) {
         stbi__uint32 img_len = ((((a->s->img_n * x * depth) + 7) >> 3) + 1) * y;
         if (!stbi__create_png_image_raw(a, image_data, image_data_len, out_n, x, y, depth, color)) {
            STBI_FREE(final);
            return 0;
         }
         for (j=0; j < y; ++j) {
            for (i=0; i < x; ++i) {
               int out_y = j*yspc[p]+yorig[p];
               int out_x = i*xspc[p]+xorig[p];
               memcpy(final + out_y*a->s->img_x*out_bytes + out_x*out_bytes,
                      a->out + (j*x+i)*out_bytes, out_bytes);
            }
         }
         STBI_FREE(a->out);
         image_data += img_len;
         image_data_len -= img_len;
      }
   }
   a->out = final;

   return 1;
}

static int stbi__compute_transparency(stbi__png *z, stbi_uc tc[3], int out_n)
{
   stbi__context *s = z->s;
   stbi__uint32 i, pixel_count = s->img_x * s->img_y;
   stbi_uc *p = z->out;

   // compute color-based transparency, assuming we've
   // already got 255 as the alpha value in the output
   STBI_ASSERT(out_n == 2 || out_n == 4);

   if (out_n == 2) {
      for (i=0; i < pixel_count; ++i) {
         p[1] = (p[0] == tc[0] ? 0 : 255);
         p += 2;
      }
   } else {
      for (i=0; i < pixel_count; ++i) {
         if (p[0] == tc[0] && p[1] == tc[1] && p[2] == tc[2])
            p[3] = 0;
         p += 4;
      }
   }
   return 1;
}

static int stbi__compute_transparency16(stbi__png *z, stbi__uint16 tc[3], int out_n)
{
   stbi__context *s = z->s;
   stbi__uint32 i, pixel_count = s->img_x * s->img_y;
   stbi__uint16 *p = (stbi__uint16*) z->out;

   // compute color-based transparency, assuming we've
   // already got 65535 as the alpha value in the output
   STBI_ASSERT(out_n == 2 || out_n == 4);

   if (out_n == 2) {
      for (i = 0; i < pixel_count; ++i) {
         p[1] = (p[0] == tc[0] ? 0 : 65535);
         p += 2;
      }
   } else {
      for (i = 0; i < pixel_count; ++i) {
         if (p[0] == tc[0] && p[1] == tc[1] && p[2] == tc[2])
            p[3] = 0;
         p += 4;
      }
   }
   return 1;
}

static int stbi__expand_png_palette(stbi__png *a, stbi_uc *palette, int len, int pal_img_n)
{
   stbi__uint32 i, pixel_count = a->s->img_x * a->s->img_y;
   stbi_uc *p, *temp_out, *orig = a->out;

   p = (stbi_uc *) stbi__malloc_mad2(pixel_count, pal_img_n, 0);
   if (p == NULL) return stbi__err("outofmem", "Out of memory");

   // between here and free(out) below, exitting would leak
   temp_out = p;

   if (pal_img_n == 3) {
      for (i=0; i < pixel_count; ++i) {
         int n = orig[i]*4;
         p[0] = palette[n  ];
         p[1] = palette[n+1];
         p[2] = palette[n+2];
         p += 3;
      }
   } else {
      for (i=0; i < pixel_count; ++i) {
         int n = orig[i]*4;
         p[0] = palette[n  ];
         p[1] = palette[n+1];
         p[2] = palette[n+2];
         p[3] = palette[n+3];
         p += 4;
      }
   }
   STBI_FREE(a->out);
   a->out = temp_out;

   STBI_NOTUSED(len);

   return 1;
}

static int stbi__unpremultiply_on_load_global = 0;
static int stbi__de_iphone_flag_global = 0;

STBIDEF void stbi_set_unpremultiply_on_load(int flag_true_if_should_unpremultiply)
{
   stbi__unpremultiply_on_load_global = flag_true_if_should_unpremultiply;
}

STBIDEF void stbi_convert_iphone_png_to_rgb(int flag_true_if_should_convert)
{
   stbi__de_iphone_flag_global = flag_true_if_should_convert;
}

#ifndef STBI_THREAD_LOCAL
#define stbi__unpremultiply_on_load  stbi__unpremultiply_on_load_global
#define stbi__de_iphone_flag  stbi__de_iphone_flag_global
#else
static STBI_THREAD_LOCAL int stbi__unpremultiply_on_load_local, stbi__unpremultiply_on_load_set;
static STBI_THREAD_LOCAL int stbi__de_iphone_flag_local, stbi__de_iphone_flag_set;

STBIDEF void stbi_set_unpremultiply_on_load_thread(int flag_true_if_should_unpremultiply)
{
   stbi__unpremultiply_on_load_local = flag_true_if_should_unpremultiply;
   stbi__unpremultiply_on_load_set = 1;
}

STBIDEF void stbi_convert_iphone_png_to_rgb_thread(int flag_true_if_should_convert)
{
   stbi__de_iphone_flag_local = flag_true_if_should_convert;
   stbi__de_iphone_flag_set = 1;
}

#define stbi__unpremultiply_on_load  (stbi__unpremultiply_on_load_set           \
                                       ? stbi__unpremultiply_on_load_local      \
                                       : stbi__unpremultiply_on_load_global)
#define stbi__de_iphone_flag  (stbi__de_iphone_flag_set                         \
                                ? stbi__de_iphone_flag_local                    \
                                : stbi__de_iphone_flag_global)
#endif // STBI_THREAD_LOCAL

static void stbi__de_iphone(stbi__png *z)
{
   stbi__context *s = z->s;
   stbi__uint32 i, pixel_count = s->img_x * s->img_y;
   stbi_uc *p = z->out;

   if (s->img_out_n == 3) {  // convert bgr to rgb
      for (i=0; i < pixel_count; ++i) {
         stbi_uc t = p[0];
         p[0] = p[2];
         p[2] = t;
         p += 3;
      }
   } else {
      STBI_ASSERT(s->img_out_n == 4);
      if (stbi__unpremultiply_on_load) {
         // convert bgr to rgb and unpremultiply
         for (i=0; i < pixel_count; ++i) {
            stbi_uc a = p[3];
            stbi_uc t = p[0];
            if (a) {
               stbi_uc half = a / 2;
               p[0] = (p[2] * 255 + half) / a;
               p[1] = (p[1] * 255 + half) / a;
               p[2] = ( t   * 255 + half) / a;
            } else {
               p[0] = p[2];
               p[2] = t;
            }
            p += 4;
         }
      } else {
         // convert bgr to rgb
         for (i=0; i < pixel_count; ++i) {
            stbi_uc t = p[0];
            p[0] = p[2];
            p[2] = t;
            p += 4;
         }
      }
   }
}

#define STBI__PNG_TYPE(a,b,c,d)  (((unsigned) (a) << 24) + ((unsigned) (b) << 16) + ((unsigned) (c) << 8) + (unsigned) (d))

static int stbi__parse_png_file(stbi__png *z, int scan, int req_comp)
{
   stbi_uc palette[1024], pal_img_n=0;
   stbi_uc has_trans=0, tc[3]={0,0,0};
   stbi__uint16 tc16[3];
   stbi__uint32 ioff=0, idata_limit=0, i, pal_len=0;
   int first=1,k,interlace=0, color=0;
   stbi__context *s = z->s;

   z->expanded = NULL;
   z->idata = NULL;
   z->out = NULL;
   z->is_iphone = 0;

   if (!stbi__check_png_header(s)) return 0;

   if (scan == STBI__SCAN_type) return 1;

   for (;;) {
      stbi__pngchunk c = stbi__get_chunk_header(s);
      switch (c.type) {
         case STBI__PNG_TYPE('C','g','B','I'):
            z->is_iphone = 1;
            stbi__skip(s, c.length);
            break;
         case STBI__PNG_TYPE('I','H','D','R'): {
            int comp,filter;
            if (!first) return stbi__err("multiple IHDR","Corrupt PNG");
            first = 0;
            if (c.length != 13) return stbi__err("bad IHDR len","Corrupt PNG");
            s->img_x = stbi__get32be(s);
            s->img_y = stbi__get32be(s);
            if (s->img_y > STBI_MAX_DIMENSIONS) return stbi__err("too large","Very large image (corrupt?)");
            if (s->img_x > STBI_MAX_DIMENSIONS) return stbi__err("too large","Very large image (corrupt?)");
            z->depth = stbi__get8(s);  if (z->depth != 1 && z->depth != 2 && z->depth != 4 && z->depth != 8 && z->depth != 16)  return stbi__err("1/2/4/8/16-bit only","PNG not supported: 1/2/4/8/16-bit only");
            color = stbi__get8(s);  if (color > 6)         return stbi__err("bad ctype","Corrupt PNG");
            if (color == 3 && z->depth == 16)                  return stbi__err("bad ctype","Corrupt PNG");
            if (color == 3) pal_img_n = 3; else if (color & 1) return stbi__err("bad ctype","Corrupt PNG");
            if (z->depth < 8 && color != 0 && color != 3) return stbi__err("bad ctype","Corrupt PNG");
            comp  = stbi__get8(s);  if (comp) return stbi__err("bad comp method","Corrupt PNG");
            filter= stbi__get8(s);  if (filter) return stbi__err("bad filter method","Corrupt PNG");
            interlace = stbi__get8(s); if (interlace>1) return stbi__err("bad interlace method","Corrupt PNG");
            if (!s->img_x || !s->img_y) return stbi__err("0-pixel image","Corrupt PNG");
            if (!pal_img_n) {
               s->img_n = (color & 2 ? 3 : 1) + (color & 4 ? 1 : 0);
               if ((1 << 30) / s->img_x / s->img_n < s->img_y) return stbi__err("too large", "Image too large to decode");
            } else {
               // if paletted, then pal_n is our final components, and
               // img_n is # components to decompress/filter.
               s->img_n = 1;
               if ((1 << 30) / s->img_x / 4 < s->img_y) return stbi__err("too large","Corrupt PNG");
               memset(palette, 0, sizeof(palette));
            }
            // even with SCAN_header, have to scan to see if we have a tRNS
            break;
         }

         case STBI__PNG_TYPE('P','L','T','E'):  {
            if (first) return stbi__err("first not IHDR", "Corrupt PNG");
            if (c.length > 256*3) return stbi__err("invalid PLTE","Corrupt PNG");
            pal_len = c.length / 3;
            if (pal_len * 3 != c.length) return stbi__err("invalid PLTE","Corrupt PNG");
            for (i=0; i < pal_len; ++i) {
               palette[i*4+0] = stbi__get8(s);
               palette[i*4+1] = stbi__get8(s);
               palette[i*4+2] = stbi__get8(s);
               palette[i*4+3] = 255;
            }
            break;
         }

         case STBI__PNG_TYPE('t','R','N','S'): {
            if (first) return stbi__err("first not IHDR", "Corrupt PNG");
            if (z->idata) return stbi__err("tRNS after IDAT","Corrupt PNG");
            if (pal_img_n) {
               if (scan == STBI__SCAN_header) { s->img_n = 4; return 1; }
               if (pal_len == 0) return stbi__err("tRNS before PLTE","Corrupt PNG");
               if (c.length > pal_len) return stbi__err("bad tRNS len","Corrupt PNG");
               pal_img_n = 4;
               for (i=0; i < c.length; ++i)
                  palette[i*4+3] = stbi__get8(s);
            } else {
               if (!(s->img_n & 1)) return stbi__err("tRNS with alpha","Corrupt PNG");
               if (c.length != (stbi__uint32) s->img_n*2) return stbi__err("bad tRNS len","Corrupt PNG");
               has_trans = 1;
               // non-paletted with tRNS = constant alpha. if header-scanning, we can stop now.
               if (scan == STBI__SCAN_header) { ++s->img_n; return 1; }
               if (z->depth == 16) {
                  for (k = 0; k < s->img_n && k < 3; ++k) // extra loop test to suppress false GCC warning
                     tc16[k] = (stbi__uint16)stbi__get16be(s); // copy the values as-is
               } else {
                  for (k = 0; k < s->img_n && k < 3; ++k)
                     tc[k] = (stbi_uc)(stbi__get16be(s) & 255) * stbi__depth_scale_table[z->depth]; // non 8-bit images will be larger
               }
            }
            break;
         }

         case STBI__PNG_TYPE('I','D','A','T'): {
            if (first) return stbi__err("first not IHDR", "Corrupt PNG");
            if (pal_img_n && !pal_len) return stbi__err("no PLTE","Corrupt PNG");
            if (scan == STBI__SCAN_header) {
               // header scan definitely stops at first IDAT
               if (pal_img_n)
                  s->img_n = pal_img_n;
               return 1;
            }
            if (c.length > (1u << 30)) return stbi__err("IDAT size limit", "IDAT section larger than 2^30 bytes");
            if (!stbi__addsizes_valid(ioff, c.length)) return 0;
            if (ioff + c.length > idata_limit) {
               stbi__uint32 idata_limit_old = idata_limit;
               stbi_uc *p;
               if (idata_limit == 0) idata_limit = c.length > 4096 ? c.length : 4096;
               while (ioff + c.length > idata_limit) {
                  if (idata_limit > INT_MAX/2) return stbi__err("IDAT size limit", "Too much image data");
                  idata_limit *= 2;
               }
               STBI_NOTUSED(idata_limit_old);
               p = (stbi_uc *) STBI_REALLOC_SIZED(z->idata, idata_limit_old, idata_limit); if (p == NULL) return stbi__err("outofmem", "Out of memory");
               z->idata = p;
            }
            if (!stbi__getn(s, z->idata+ioff,c.length)) return stbi__err("outofdata","Corrupt PNG");
            ioff += c.length;
            break;
         }

         case STBI__PNG_TYPE('I','E','N','D'): {
            stbi__uint32 raw_len, bpl;
            if (first) return stbi__err("first not IHDR", "Corrupt PNG");
            if (scan != STBI__SCAN_load) return 1;
            if (z->idata == NULL) return stbi__err("no IDAT","Corrupt PNG");
            // initial guess for decoded data size to avoid unnecessary reallocs
            bpl = (s->img_x * z->depth + 7) / 8; // bytes per line, per component
            raw_len = bpl * s->img_y * s->img_n /* pixels */ + s->img_y /* filter mode per row */;
            z->expanded = (stbi_uc *) stbi_zlib_decode_malloc_guesssize_headerflag((char *) z->idata, ioff, raw_len, (int *) &raw_len, !z->is_iphone);
            if (z->expanded == NULL) return 0; // zlib should set error
            STBI_FREE(z->idata); z->idata = NULL;
            if ((req_comp == s->img_n+1 && req_comp != 3 && !pal_img_n) || has_trans)
               s->img_out_n = s->img_n+1;
            else
               s->img_out_n = s->img_n;
            if (!stbi__create_png_image(z, z->expanded, raw_len, s->img_out_n, z->depth, color, interlace)) return 0;
            if (has_trans) {
               if (z->depth == 16) {
                  if (!stbi__compute_transparency16(z, tc16, s->img_out_n)) return 0;
               } else {
                  if (!stbi__compute_transparency(z, tc, s->img_out_n)) return 0;
               }
            }
            if (z->is_iphone && stbi__de_iphone_flag && s->img_out_n > 2)
               stbi__de_iphone(z);
            if (pal_img_n) {
               // pal_img_n == 3 or 4
               s->img_n = pal_img_n; // record the actual colors we had
               s->img_out_n = pal_img_n;
               if (req_comp >= 3) s->img_out_n = req_comp;
               if (!stbi__expand_png_palette(z, palette, pal_len, s->img_out_n))
                  return 0;
            } else if (has_trans) {
               // non-paletted image with tRNS -> source image has (constant) alpha
               ++s->img_n;
            }
            STBI_FREE(z->expanded); z->expanded = NULL;
            // end of PNG chunk, read and skip CRC
            stbi__get32be(s);
            return 1;
         }

         default:
            // if critical, fail
            if (first) return stbi__err("first not IHDR", "Corrupt PNG");
            if ((c.type & (1 << 29)) == 0) {
               return stbi__err("PNG chunk not known", "PNG not supported: unknown PNG chunk type");
            }
            stbi__skip(s, c.length);
            break;
      }
      // end of PNG chunk, read and skip CRC
      stbi__get32be(s);
   }
}

static void *stbi__do_png(stbi__png *p, int *x, int *y, int *n, int req_comp, stbi__result_info *ri)
{
   void *result=NULL;
   if (req_comp < 0 || req_comp > 4) return stbi__errpuc("bad req_comp", "Internal error");
   if (stbi__parse_png_file(p, STBI__SCAN_load, req_comp)) {
      if (p->depth <= 8)
         ri->bits_per_channel = 8;
      else if (p->depth == 16)
         ri->bits_per_channel = 16;
      else
         return stbi__errpuc("bad bits_per_channel", "PNG not supported: unsupported color depth");
      result = p->out;
      p->out = NULL;
      if (req_comp && req_comp != p->s->img_out_n) {
         if (ri->bits_per_channel == 8)
            result = stbi__convert_format((unsigned char *) result, p->s->img_out_n, req_comp, p->s->img_x, p->s->img_y);
         else
            result = stbi__convert_format16((stbi__uint16 *) result, p->s->img_out_n, req_comp, p->s->img_x, p->s->img_y);
         p->s->img_out_n = req_comp;
         if (result == NULL) return result;
      }
      *x = p->s->img_x;
      *y = p->s->img_y;
      if (n) *n = p->s->img_n;
   }
   STBI_FREE(p->out);      p->out      = NULL;
   STBI_FREE(p->expanded); p->expanded = NULL;
   STBI_FREE(p->idata);    p->idata    = NULL;

   return result;
}

static void *stbi__png_load(stbi__context *s, int *x, int *y, int *comp, int req_comp, stbi__result_info *ri)
{
   stbi__png p;
   p.s = s;
   return stbi__do_png(&p, x,y,comp,req_comp, ri);
}

static int stbi__png_test(stbi__context *s)
{
   int r;
   r = stbi__check_png_header(s);
   stbi__rewind(s);
   return r;
}

static int stbi__png_info(stbi__context *s, stbi_info_res *res)
{
   stbi__png p;
   p.s = s;
   if (!stbi__parse_png_file(&p, STBI__SCAN_header, 0)) {
      stbi__rewind( p.s );
      return 0;
   }
   res->type = STBI_type_png;
   res->x = p.s->img_x;
   res->y = p.s->img_y;
   res->comp = p.s->img_n;
   res->is_16_bit = p.depth == 16;
   res->is_iphone_png = p.is_iphone;
   return 1;
}
#endif

// Microsoft/Windows BMP image

#ifndef STBI_NO_BMP
static int stbi__bmp_test_raw(stbi__context *s)
{
   int r;
   int sz;
   if (stbi__get8(s) != 'B') return 0;
   if (stbi__get8(s) != 'M') return 0;
   stbi__get32le(s); // discard filesize
   stbi__get16le(s); // discard reserved
   stbi__get16le(s); // discard reserved
   stbi__get32le(s); // discard data offset
   sz = stbi__get32le(s);
   r = (sz == 12 || sz == 40 || sz == 56 || sz == 108 || sz == 124);
   return r;
}

static int stbi__bmp_test(stbi__context *s)
{
   int r = stbi__bmp_test_raw(s);
   stbi__rewind(s);
   return r;
}


// returns 0..31 for the highest set bit
static int stbi__high_bit(unsigned int z)
{
   int n=0;
   if (z == 0) return -1;
   if (z >= 0x10000) { n += 16; z >>= 16; }
   if (z >= 0x00100) { n +=  8; z >>=  8; }
   if (z >= 0x00010) { n +=  4; z >>=  4; }
   if (z >= 0x00004) { n +=  2; z >>=  2; }
   if (z >= 0x00002) { n +=  1;/* >>=  1;*/ }
   return n;
}

static int stbi__bitcount(unsigned int a)
{
   a = (a & 0x55555555) + ((a >>  1) & 0x55555555); // max 2
   a = (a & 0x33333333) + ((a >>  2) & 0x33333333); // max 4
   a = (a + (a >> 4)) & 0x0f0f0f0f; // max 8 per 4, now 8 bits
   a = (a + (a >> 8)); // max 16 per 8 bits
   a = (a + (a >> 16)); // max 32 per 8 bits
   return a & 0xff;
}

// extract an arbitrarily-aligned N-bit value (N=bits)
// from v, and then make it 8-bits long and fractionally
// extend it to full full range.
static int stbi__shiftsigned(unsigned int v, int shift, int bits)
{
   static unsigned int mul_table[9] = {
      0,
      0xff/*0b11111111*/, 0x55/*0b01010101*/, 0x49/*0b01001001*/, 0x11/*0b00010001*/,
      0x21/*0b00100001*/, 0x41/*0b01000001*/, 0x81/*0b10000001*/, 0x01/*0b00000001*/,
   };
   static unsigned int shift_table[9] = {
      0, 0,0,1,0,2,4,6,0,
   };
   if (shift < 0)
      v <<= -shift;
   else
      v >>= shift;
   STBI_ASSERT(v < 256);
   v >>= (8-bits);
   STBI_ASSERT(bits >= 0 && bits <= 8);
   return (int) ((unsigned) v * mul_table[bits]) >> shift_table[bits];
}

typedef struct
{
   int bpp, offset, hsz;
   unsigned int mr,mg,mb,ma, all_a;
   int extra_read;
} stbi__bmp_data;

static int stbi__bmp_set_mask_defaults(stbi__bmp_data *info, int compress)
{
   // BI_BITFIELDS specifies masks explicitly, don't override
   if (compress == 3)
      return 1;

   if (compress == 0) {
      if (info->bpp == 16) {
         info->mr = 31u << 10;
         info->mg = 31u <<  5;
         info->mb = 31u <<  0;
         info->ma = 0;
      } else if (info->bpp == 32) {
         info->mr = 0xffu << 16;
         info->mg = 0xffu <<  8;
         info->mb = 0xffu <<  0;
         info->ma = 0; // BI_BITFIELDS BMPs can have alpha, but BI_RGB ones never do
         info->all_a = 0; // if all_a is 0 at end, then we loaded alpha channel but it was all 0
      } else {
         // otherwise, use defaults, which is all-0
         info->mr = info->mg = info->mb = info->ma = 0;
      }
      return 1;
   }
   return 0; // error
}

static void *stbi__bmp_parse_header(stbi__context *s, stbi__bmp_data *info)
{
   int hsz;
   if (stbi__get8(s) != 'B' || stbi__get8(s) != 'M') return stbi__errpuc("not BMP", "Corrupt BMP");
   stbi__get32le(s); // discard filesize
   stbi__get16le(s); // discard reserved
   stbi__get16le(s); // discard reserved
   info->offset = stbi__get32le(s);
   info->hsz = hsz = stbi__get32le(s);
   info->mr = info->mg = info->mb = info->ma = 0;
   info->extra_read = 14;

   if (info->offset < 0) return stbi__errpuc("bad BMP", "bad BMP");

   if (hsz != 12 && hsz != 40 && hsz != 56 && hsz != 108 && hsz != 124) return stbi__errpuc("unknown BMP", "BMP type not supported: unknown");
   if (hsz == 12) {
      s->img_x = stbi__get16le(s);
      s->img_y = stbi__get16le(s);
   } else {
      s->img_x = stbi__get32le(s);
      s->img_y = stbi__get32le(s);
   }
   if (stbi__get16le(s) != 1) return stbi__errpuc("bad BMP", "bad BMP");
   info->bpp = stbi__get16le(s);
   if (hsz != 12) {
      int compress = stbi__get32le(s);
      if (compress == 1 || compress == 2) return stbi__errpuc("BMP RLE", "BMP type not supported: RLE");
      if (compress >= 4) return stbi__errpuc("BMP JPEG/PNG", "BMP type not supported: unsupported compression"); // this includes PNG/JPEG modes
      if (compress == 3 && info->bpp != 16 && info->bpp != 32) return stbi__errpuc("bad BMP", "bad BMP"); // bitfields requires 16 or 32 bits/pixel
      stbi__get32le(s); // discard sizeof
      stbi__get32le(s); // discard hres
      stbi__get32le(s); // discard vres
      stbi__get32le(s); // discard colorsused
      stbi__get32le(s); // discard max important
      if (hsz == 40) { // BITMAPINFOHEADER
         if (info->bpp == 16 || info->bpp == 32) {
            if (compress == 0) {
               stbi__bmp_set_mask_defaults(info, compress);
            } else if (compress == 3) {
               info->mr = stbi__get32le(s);
               info->mg = stbi__get32le(s);
               info->mb = stbi__get32le(s);
               info->extra_read += 12;
               // not documented, but generated by photoshop and handled by mspaint
               if (info->mr == info->mg && info->mg == info->mb) {
                  // ?!?!?
                  return stbi__errpuc("bad BMP", "bad BMP");
               }
            } else
               return stbi__errpuc("bad BMP", "bad BMP");
         }
      } else {
         // V3/V4/V5 header
         int i;
         if (hsz != 56 && hsz != 108 && hsz != 124)
            return stbi__errpuc("bad BMP", "bad BMP");
         info->mr = stbi__get32le(s);
         info->mg = stbi__get32le(s);
         info->mb = stbi__get32le(s);
         info->ma = stbi__get32le(s);
         if (compress != 3) // override mr/mg/mb unless in BI_BITFIELDS mode, as per docs
            stbi__bmp_set_mask_defaults(info, compress);
         if (hsz >= 108) {
            stbi__get32le(s); // discard color space
            for (i=0; i < 12; ++i)
               stbi__get32le(s); // discard color space parameters
         }
         if (hsz == 124) {
            stbi__get32le(s); // discard rendering intent
            stbi__get32le(s); // discard offset of profile data
            stbi__get32le(s); // discard size of profile data
            stbi__get32le(s); // discard reserved
         }
      }
   }
   return (void *) 1;
}


static void *stbi__bmp_load(stbi__context *s, int *x, int *y, int *comp, int req_comp, stbi__result_info *ri)
{
   stbi_uc *out;
   unsigned int mr=0,mg=0,mb=0,ma=0, all_a;
   stbi_uc pal[256][4];
   int psize=0,i,j,width;
   int flip_vertically, pad, target;
   int bytes_read_so_far;
   stbi__bmp_data info;
   STBI_NOTUSED(ri);

   info.all_a = 255;
   if (stbi__bmp_parse_header(s, &info) == NULL)
      return NULL; // error code already set

   if (s->img_y > STBI_MAX_DIMENSIONS || (int)s->img_y < -STBI_MAX_DIMENSIONS || !s->img_y ||
       s->img_x > STBI_MAX_DIMENSIONS || s->img_x <= 0) {
      return stbi__errpuc("bad size","Invalid image dimensions (corrupt?)");
   }

   flip_vertically = ((int) s->img_y) > 0;
   s->img_y = abs((int) s->img_y);

   mr = info.mr;
   mg = info.mg;
   mb = info.mb;
   ma = info.ma;
   all_a = info.all_a;

   bytes_read_so_far = info.hsz + info.extra_read;
   if (info.offset < bytes_read_so_far)
      return stbi__errpuc("bad header", "Corrupt BMP");

   if (info.hsz == 12) {
      if (info.bpp < 24)
         psize = (info.offset - bytes_read_so_far) / 3;
   } else {
      if (info.bpp < 16)
         psize = (info.offset - bytes_read_so_far) >> 2;
   }
   if (psize == 0) {
      // accept some number of extra bytes after the header, but if the offset points either to before
      // the header ends or implies a large amount of extra data, reject the file as malformed
      int header_limit = 1024; // max we actually read is below 256 bytes currently.
      int extra_data_limit = 256*4; // what ordinarily goes here is a palette; 256 entries*4 bytes is its max size.
      if (bytes_read_so_far <= 0 || bytes_read_so_far > header_limit) {
         return stbi__errpuc("bad header", "Corrupt BMP");
      }
      // we established that bytes_read_so_far is positive and sensible.
      // the first half of this test rejects offsets that are either too small positives, or
      // negative, and guarantees that info.offset >= bytes_read_so_far > 0. this in turn
      // ensures the number computed in the second half of the test can't overflow.
      if (info.offset < bytes_read_so_far || info.offset - bytes_read_so_far > extra_data_limit) {
         return stbi__errpuc("bad offset", "Corrupt BMP");
      } else {
         stbi__skip(s, info.offset - bytes_read_so_far);
      }
   }

   if (info.bpp == 24 && ma == 0xff000000)
      s->img_n = 3;
   else
      s->img_n = ma ? 4 : 3;
   if (req_comp && req_comp >= 3) // we can directly decode 3 or 4
      target = req_comp;
   else
      target = s->img_n; // if they want monochrome, we'll post-convert

   // sanity-check size
   if (!stbi__mad3sizes_valid(target, s->img_x, s->img_y, 0))
      return stbi__errpuc("too large", "Corrupt BMP");

   out = (stbi_uc *) stbi__malloc_mad3(target, s->img_x, s->img_y, 0);
   if (!out) return stbi__errpuc("outofmem", "Out of memory");
   if (info.bpp < 16) {
      int z=0;
      if (psize == 0 || psize > 256) { STBI_FREE(out); return stbi__errpuc("invalid", "Corrupt BMP"); }
      memset(pal, 0, sizeof(pal));
      for (i=0; i < psize; ++i) {
         pal[i][2] = stbi__get8(s);
         pal[i][1] = stbi__get8(s);
         pal[i][0] = stbi__get8(s);
         if (info.hsz != 12) stbi__get8(s);
         pal[i][3] = 255;
      }
      stbi__skip(s, info.offset - info.extra_read - info.hsz - psize * (info.hsz == 12 ? 3 : 4));
      if (info.bpp == 1) width = (s->img_x + 7) >> 3;
      else if (info.bpp == 4) width = (s->img_x + 1) >> 1;
      else if (info.bpp == 8) width = s->img_x;
      else { STBI_FREE(out); return stbi__errpuc("bad bpp", "Corrupt BMP"); }
      pad = (-width)&3;
      if (info.bpp == 1) {
         for (j=0; j < (int) s->img_y; ++j) {
            int bit_offset = 7, v = stbi__get8(s);
            for (i=0; i < (int) s->img_x; ++i) {
               int color = (v>>bit_offset)&0x1;
               out[z++] = pal[color][0];
               out[z++] = pal[color][1];
               out[z++] = pal[color][2];
               if (target == 4) out[z++] = 255;
               if (i+1 == (int) s->img_x) break;
               if((--bit_offset) < 0) {
                  bit_offset = 7;
                  v = stbi__get8(s);
               }
            }
            stbi__skip(s, pad);
         }
      } else {
         for (j=0; j < (int) s->img_y; ++j) {
            for (i=0; i < (int) s->img_x; i += 2) {
               int v=stbi__get8(s),v2=0;
               if (info.bpp == 4) {
                  v2 = v & 15;
                  v >>= 4;
               }
               out[z++] = pal[v][0];
               out[z++] = pal[v][1];
               out[z++] = pal[v][2];
               if (target == 4) out[z++] = 255;
               if (i+1 == (int) s->img_x) break;
               v = (info.bpp == 8) ? stbi__get8(s) : v2;
               out[z++] = pal[v][0];
               out[z++] = pal[v][1];
               out[z++] = pal[v][2];
               if (target == 4) out[z++] = 255;
            }
            stbi__skip(s, pad);
         }
      }
   } else {
      int rshift=0,gshift=0,bshift=0,ashift=0,rcount=0,gcount=0,bcount=0,acount=0;
      int z = 0;
      int easy=0;
      stbi_uc alpha_override=0;
      // psize is 0, already skipped to line data above
      if (info.bpp == 24) width = 3 * s->img_x;
      else if (info.bpp == 16) width = 2*s->img_x;
      else /* bpp = 32 and pad = 0 */ width=0;
      pad = (-width) & 3;
      if (info.bpp == 24) {
         easy = 1;
      } else if (info.bpp == 32) {
         if (info.hsz < 56) // before v3 header, no real alpha support, so treat alpha as not present
            ma = 0;
         if (mb == 0xff && mg == 0xff00 && mr == 0x00ff0000 && (ma == 0xff000000 || ma == 0)) {
            easy = 2;
            alpha_override = ma ? 0 : 255;
         }
      }
      if (!easy) {
         if (!mr || !mg || !mb) { STBI_FREE(out); return stbi__errpuc("bad masks", "Corrupt BMP"); }
         // right shift amt to put high bit in position #7
         rshift = stbi__high_bit(mr)-7; rcount = stbi__bitcount(mr);
         gshift = stbi__high_bit(mg)-7; gcount = stbi__bitcount(mg);
         bshift = stbi__high_bit(mb)-7; bcount = stbi__bitcount(mb);
         ashift = stbi__high_bit(ma)-7; acount = stbi__bitcount(ma);
         if (rcount > 8 || gcount > 8 || bcount > 8 || acount > 8) { STBI_FREE(out); return stbi__errpuc("bad masks", "Corrupt BMP"); }
      }
      for (j=0; j < (int) s->img_y; ++j) {
         if (easy) {
            for (i=0; i < (int) s->img_x; ++i) {
               unsigned char a;
               out[z+2] = stbi__get8(s);
               out[z+1] = stbi__get8(s);
               out[z+0] = stbi__get8(s);
               z += 3;
               a = (easy == 2 ? (stbi__get8(s) | alpha_override) : 255);
               all_a |= a;
               if (target == 4) out[z++] = a;
            }
         } else {
            int bpp = info.bpp;
            for (i=0; i < (int) s->img_x; ++i) {
               stbi__uint32 v = (bpp == 16 ? (stbi__uint32) stbi__get16le(s) : stbi__get32le(s));
               unsigned int a;
               out[z++] = STBI__BYTECAST(stbi__shiftsigned(v & mr, rshift, rcount));
               out[z++] = STBI__BYTECAST(stbi__shiftsigned(v & mg, gshift, gcount));
               out[z++] = STBI__BYTECAST(stbi__shiftsigned(v & mb, bshift, bcount));
               a = (ma ? stbi__shiftsigned(v & ma, ashift, acount) : 255);
               all_a |= a;
               if (target == 4) out[z++] = STBI__BYTECAST(a);
            }
         }
         stbi__skip(s, pad);
      }
   }

   // if alpha channel is all 0s, replace with all 255s
   if (target == 4 && all_a == 0)
      for (i=4*s->img_x*s->img_y-1; i >= 0; i -= 4)
         out[i] = 255;

   if (flip_vertically)
      stbi__vertical_flip(out, s->img_x, s->img_y, target);

   if (req_comp && req_comp != target) {
      out = stbi__convert_format(out, target, req_comp, s->img_x, s->img_y);
      if (out == NULL) return out; // stbi__convert_format frees input on failure
   }

   *x = s->img_x;
   *y = s->img_y;
   if (comp) *comp = s->img_n;
   return out;
}
#endif

// Targa Truevision - TGA
// by Jonathan Dummer
#ifndef STBI_NO_TGA

// returns STBI_rgb or whatever, 0 on error
static int stbi__tga_get_comp(int bits_per_pixel, int is_grey, int* is_rgb16)
{
   // only RGB or RGBA (incl. 16bit) or grey allowed
   if (is_rgb16) *is_rgb16 = 0;
   if (is_grey && bits_per_pixel == 16) return STBI_grey_alpha;
   if (bits_per_pixel == 15 || bits_per_pixel == 16) {
      if (is_rgb16) *is_rgb16 = 1;
      return STBI_rgb;
   }

   switch (bits_per_pixel) {
   case 8: return STBI_grey;
   case 24: return STBI_rgb;
   case 32: return STBI_rgb_alpha;
   default: return 0;
   }
}

static int stbi__tga_info_impl(stbi__context *s, int *x, int *y, int *comp)
{
   int tga_w, tga_h, tga_comp, tga_image_type, tga_bits_per_pixel, tga_colormap_bpp;
   int sz, tga_colormap_type;
   stbi__get8(s);                   // discard Offset
   tga_colormap_type = stbi__get8(s); // colormap type
   if (tga_colormap_type > 1) return 0; // only RGB/indexed allowed
   tga_image_type = stbi__get8(s); // image type
   if (tga_colormap_type == 1) { // colormapped (paletted) image
      if (tga_image_type != 1 && tga_image_type != 9) return 0;
      stbi__skip(s,4);       // skip index of first colormap entry and number of entries
      sz = stbi__get8(s);    //   check bits per palette color entry
      if ((sz != 8) && (sz != 15) && (sz != 16) && (sz != 24) && (sz != 32)) return 0;
      stbi__skip(s,4);       // skip image x and y origin
      tga_colormap_bpp = sz;
   } else { // "normal" image w/o colormap - only RGB or grey allowed, +/- RLE
      if ((tga_image_type != 2) && (tga_image_type != 3) && (tga_image_type != 10) && (tga_image_type != 11)) {
         return 0; // only RGB or grey allowed, +/- RLE
      }
      stbi__skip(s,9); // skip colormap specification and image x/y origin
      tga_colormap_bpp = 0;
   }
   tga_w = stbi__get16le(s);
   tga_h = stbi__get16le(s);
   if (tga_w < 1 || tga_h < 1) return 0;
   tga_bits_per_pixel = stbi__get8(s); // bits per pixel
   stbi__get8(s); // ignore alpha bits
   if (tga_colormap_bpp != 0) {
      // only support 8- and 16-bit indexes for colormaps
      if((tga_bits_per_pixel != 8) && (tga_bits_per_pixel != 16)) return 0;
      tga_comp = stbi__tga_get_comp(tga_colormap_bpp, 0, NULL);
   } else {
      tga_comp = stbi__tga_get_comp(tga_bits_per_pixel, (tga_image_type == 3) || (tga_image_type == 11), NULL);
   }
   if (!tga_comp) return 0;
   if (x) *x = tga_w;
   if (y) *y = tga_h;
   if (comp) *comp = tga_comp;
   return 1;                   // seems to have passed everything
}

static int stbi__tga_info(stbi__context *s, stbi_info_res *res)
{
   if (!stbi__tga_info_impl(s, &res->x, &res->y, &res->comp)) {
      stbi__rewind(s);
      return 0;
   }
   res->type = STBI_type_tga;
   return 1;
}

static int stbi__tga_test(stbi__context *s)
{
   int res = stbi__tga_info_impl(s, NULL, NULL, NULL);
   stbi__rewind(s);
   return res;
}

// read 16bit value and convert to 24bit RGB
static void stbi__tga_read_rgb16(stbi__context *s, stbi_uc* out)
{
   stbi__uint16 px = (stbi__uint16)stbi__get16le(s);
   stbi__uint16 fiveBitMask = 31;
   // we have 3 channels with 5bits each
   int r = (px >> 10) & fiveBitMask;
   int g = (px >> 5) & fiveBitMask;
   int b = px & fiveBitMask;
   // Note that this saves the data in RGB(A) order, so it doesn't need to be swapped later
   out[0] = (stbi_uc)((r * 255)/31);
   out[1] = (stbi_uc)((g * 255)/31);
   out[2] = (stbi_uc)((b * 255)/31);

   // some people claim that the most significant bit might be used for alpha
   // (possibly if an alpha-bit is set in the "image descriptor byte")
   // but that only made 16bit test images completely translucent..
   // so let's treat all 15 and 16bit TGAs as RGB with no alpha.
}

static void *stbi__tga_load(stbi__context *s, int *x, int *y, int *comp, int req_comp, stbi__result_info *ri)
{
   // read in the TGA header
   int tga_offset = stbi__get8(s);
   int tga_indexed = stbi__get8(s);
   int tga_image_type = stbi__get8(s);
   int tga_is_RLE = 0;
   int tga_palette_start = stbi__get16le(s);
   int tga_palette_len = stbi__get16le(s);
   int tga_palette_bits = stbi__get8(s);
   int tga_x_origin = stbi__get16le(s);
   int tga_y_origin = stbi__get16le(s);
   int tga_width = stbi__get16le(s);
   int tga_height = stbi__get16le(s);
   int tga_bits_per_pixel = stbi__get8(s);
   int tga_comp, tga_rgb16=0;
   int tga_desc = stbi__get8(s);
   //   image data
   unsigned char *tga_data;
   unsigned char *tga_palette = NULL;
   int i, j;
   unsigned char raw_data[4] = {0,0,0,0};
   int RLE_count = 0;
   int RLE_repeating = 0;
   int read_next_pixel = 1;
   STBI_NOTUSED(ri);

   if (tga_width > STBI_MAX_DIMENSIONS || tga_height > STBI_MAX_DIMENSIONS)
      return stbi__errpuc("too large","Very large image (corrupt?)");
   if (!tga_width || !tga_height)
      return stbi__errpuc("zero size","Zero-size image");

   //   do a tiny bit of precessing
   if (tga_image_type >= 8) {
      tga_image_type -= 8;
      tga_is_RLE = 1;
   }

   //   If I'm paletted, then I'll use the number of bits from the palette
   if (tga_indexed)
      tga_comp = stbi__tga_get_comp(tga_palette_bits, 0, &tga_rgb16);
   else
      tga_comp = stbi__tga_get_comp(tga_bits_per_pixel, (tga_image_type == 3), &tga_rgb16);

   if(!tga_comp) // shouldn't really happen, stbi__tga_test() should have ensured basic consistency
      return stbi__errpuc("bad format", "Can't find out TGA pixelformat");

   //   tga info
   *x = tga_width;
   *y = tga_height;
   if (comp) *comp = tga_comp;

   if (!stbi__mad3sizes_valid(tga_width, tga_height, tga_comp, 0))
      return stbi__errpuc("too large", "Corrupt TGA");

   tga_data = (unsigned char*)stbi__malloc_mad3(tga_width, tga_height, tga_comp, 0);
   if (!tga_data) return stbi__errpuc("outofmem", "Out of memory");

   // skip to the data's starting position (offset usually = 0)
   stbi__skip(s, tga_offset);

   if (!tga_indexed && !tga_is_RLE && !tga_rgb16) {
      for (i=0; i < tga_height; ++i) {
         stbi_uc *tga_row = tga_data + i*tga_width*tga_comp;
         if (!stbi__getn(s, tga_row, tga_width * tga_comp)) {
            STBI_FREE(tga_data);
            return stbi__errpuc("premature EOF", "Corrupt TGA");
         }
      }
   } else {
      //   do I need to load a palette?
      if (tga_indexed) {
         if (tga_palette_len == 0) {  /* you have to have at least one entry! */
            STBI_FREE(tga_data);
            return stbi__errpuc("bad palette", "Corrupt TGA");
         }

         stbi__skip(s, tga_palette_start);
         tga_palette = (unsigned char*)stbi__malloc_mad2(tga_palette_len, tga_comp, 0);
         if (!tga_palette) {
            STBI_FREE(tga_data);
            return stbi__errpuc("outofmem", "Out of memory");
         }
         if (tga_rgb16) {
            stbi_uc *pal_entry = tga_palette;
            STBI_ASSERT(tga_comp == STBI_rgb);
            for (i=0; i < tga_palette_len; ++i) {
               stbi__tga_read_rgb16(s, pal_entry);
               pal_entry += tga_comp;
            }
         } else if (!stbi__getn(s, tga_palette, tga_palette_len * tga_comp)) {
            STBI_FREE(tga_data);
            STBI_FREE(tga_palette);
            return stbi__errpuc("bad palette", "Corrupt TGA");
         }
      }
      //   load the data
      for (i=0; i < tga_width * tga_height; ++i) {
         //   if I'm in RLE mode, do I need to get a RLE stbi__pngchunk?
         if (tga_is_RLE) {
            if (RLE_count == 0) {
               //   yep, get the next byte as a RLE command
               int RLE_cmd = stbi__get8(s);
               RLE_count = 1 + (RLE_cmd & 127);
               RLE_repeating = RLE_cmd >> 7;
               read_next_pixel = 1;
            } else if (!RLE_repeating) {
               read_next_pixel = 1;
            }
         } else {
            read_next_pixel = 1;
         }
         //   OK, if I need to read a pixel, do it now
         if (read_next_pixel) {
            //   load however much data we did have
            if (tga_indexed) {
               // read in index, then perform the lookup
               int pal_idx = (tga_bits_per_pixel == 8) ? stbi__get8(s) : stbi__get16le(s);
               if (pal_idx >= tga_palette_len) {
                  // invalid index
                  pal_idx = 0;
               }
               pal_idx *= tga_comp;
               for (j = 0; j < tga_comp; ++j) {
                  raw_data[j] = tga_palette[pal_idx+j];
               }
            } else if(tga_rgb16) {
               STBI_ASSERT(tga_comp == STBI_rgb);
               stbi__tga_read_rgb16(s, raw_data);
            } else {
               //   read in the data raw
               for (j = 0; j < tga_comp; ++j) {
                  raw_data[j] = stbi__get8(s);
               }
            }
            //   clear the reading flag for the next pixel
            read_next_pixel = 0;
         } // end of reading a pixel

         // copy data
         for (j = 0; j < tga_comp; ++j)
           tga_data[i*tga_comp+j] = raw_data[j];

         //   in case we're in RLE mode, keep counting down
         --RLE_count;
      }
      //   clear my palette, if I had one
      if (tga_palette != NULL) {
         STBI_FREE(tga_palette);
      }
   }

   // horizontal flip if required
   if (tga_desc & 0x10) {
      for (i = 0; i < tga_height; ++i) {
         stbi_uc *row = tga_data + i * tga_width * tga_comp;
         for (j = 0; j < tga_width/2; ++j) {
            stbi_uc *p = row + j * tga_comp;
            stbi_uc *q = row + (tga_width - 1 - j) * tga_comp;
            int k;
            for (k = 0; k < tga_comp; ++k) {
               stbi_uc t = p[k];
               p[k] = q[k];
               q[k] = t;
            }
         }
      }
   }

   // vertical flip if required
   if ((tga_desc & 0x20) == 0)
      stbi__vertical_flip(tga_data, tga_width, tga_height, tga_comp);

   // swap RGB - if the source data was RGB16, it already is in the right order
   if (tga_comp >= 3 && !tga_rgb16) {
      unsigned char* tga_pixel = tga_data;
      for (i=0; i < tga_width * tga_height; ++i) {
         unsigned char temp = tga_pixel[0];
         tga_pixel[0] = tga_pixel[2];
         tga_pixel[2] = temp;
         tga_pixel += tga_comp;
      }
   }

   // convert to target component count
   if (req_comp && req_comp != tga_comp)
      tga_data = stbi__convert_format(tga_data, tga_comp, req_comp, tga_width, tga_height);

   // these were just read for the side effect
   STBI_NOTUSED(tga_palette_bits);
   STBI_NOTUSED(tga_x_origin);
   STBI_NOTUSED(tga_y_origin);

   //   OK, done
   return tga_data;
}
#endif

// *************************************************************************************************
// Photoshop PSD loader -- PD by Thatcher Ulrich, integration by Nicolas Schulz, tweaked by STB

#ifndef STBI_NO_PSD
static int stbi__psd_test(stbi__context *s)
{
   int r = (stbi__get32be(s) == 0x38425053);
   stbi__rewind(s);
   return r;
}

static int stbi__psd_decode_rle(stbi__context *s, stbi_uc *p, int pixelCount)
{
   int count, nleft, len;

   count = 0;
   while ((nleft = pixelCount - count) > 0) {
      len = stbi__get8(s);
      if (len == 128) {
         // No-op.
      } else if (len < 128) {
         // Copy next len+1 bytes literally.
         len++;
         if (len > nleft) return 0; // corrupt data
         count += len;
         while (len) {
            *p = stbi__get8(s);
            p += 4;
            len--;
         }
      } else if (len > 128) {
         stbi_uc   val;
         // Next -len+1 bytes in the dest are replicated from next source byte.
         // (Interpret len as a negative 8-bit int.)
         len = 257 - len;
         if (len > nleft) return 0; // corrupt data
         val = stbi__get8(s);
         count += len;
         while (len) {
            *p = val;
            p += 4;
            len--;
         }
      }
   }

   return 1;
}

static void *stbi__psd_load(stbi__context *s, int *x, int *y, int *comp, int req_comp, stbi__result_info *ri, int bpc)
{
   int pixelCount;
   int channelCount, compression;
   int channel, i;
   int bitdepth;
   int w,h;
   stbi_uc *out;
   STBI_NOTUSED(ri);

   // Check identifier
   if (stbi__get32be(s) != 0x38425053)   // "8BPS"
      return stbi__errpuc("not PSD", "Corrupt PSD image");

   // Check file type version.
   if (stbi__get16be(s) != 1)
      return stbi__errpuc("wrong version", "Unsupported version of PSD image");

   // Skip 6 reserved bytes.
   stbi__skip(s, 6 );

   // Read the number of channels (R, G, B, A, etc).
   channelCount = stbi__get16be(s);
   if (channelCount < 0 || channelCount > 16)
      return stbi__errpuc("wrong channel count", "Unsupported number of channels in PSD image");

   // Read the rows and columns of the image.
   h = stbi__get32be(s);
   w = stbi__get32be(s);

   if (h > STBI_MAX_DIMENSIONS) return stbi__errpuc("too large","Very large image (corrupt?)");
   if (w > STBI_MAX_DIMENSIONS) return stbi__errpuc("too large","Very large image (corrupt?)");

   // Make sure the depth is 8 bits.
   bitdepth = stbi__get16be(s);
   if (bitdepth != 8 && bitdepth != 16)
      return stbi__errpuc("unsupported bit depth", "PSD bit depth is not 8 or 16 bit");

   // Make sure the color mode is RGB.
   // Valid options are:
   //   0: Bitmap
   //   1: Grayscale
   //   2: Indexed color
   //   3: RGB color
   //   4: CMYK color
   //   7: Multichannel
   //   8: Duotone
   //   9: Lab color
   if (stbi__get16be(s) != 3)
      return stbi__errpuc("wrong color format", "PSD is not in RGB color format");

   // Skip the Mode Data.  (It's the palette for indexed color; other info for other modes.)
   stbi__skip(s,stbi__get32be(s) );

   // Skip the image resources.  (resolution, pen tool paths, etc)
   stbi__skip(s, stbi__get32be(s) );

   // Skip the reserved data.
   stbi__skip(s, stbi__get32be(s) );

   // Find out if the data is compressed.
   // Known values:
   //   0: no compression
   //   1: RLE compressed
   compression = stbi__get16be(s);
   if (compression > 1)
      return stbi__errpuc("bad compression", "PSD has an unknown compression format");

   // Check size
   if (!stbi__mad3sizes_valid(4, w, h, 0))
      return stbi__errpuc("too large", "Corrupt PSD");

   // Create the destination image.

   if (!compression && bitdepth == 16 && bpc == 16) {
      out = (stbi_uc *) stbi__malloc_mad3(8, w, h, 0);
      ri->bits_per_channel = 16;
   } else
      out = (stbi_uc *) stbi__malloc(4 * w*h);

   if (!out) return stbi__errpuc("outofmem", "Out of memory");
   pixelCount = w*h;

   // Initialize the data to zero.
   //memset( out, 0, pixelCount * 4 );

   // Finally, the image data.
   if (compression) {
      // RLE as used by .PSD and .TIFF
      // Loop until you get the number of unpacked bytes you are expecting:
      //     Read the next source byte into n.
      //     If n is between 0 and 127 inclusive, copy the next n+1 bytes literally.
      //     Else if n is between -127 and -1 inclusive, copy the next byte -n+1 times.
      //     Else if n is 128, noop.
      // Endloop

      // The RLE-compressed data is preceded by a 2-byte data count for each row in the data,
      // which we're going to just skip.
      stbi__skip(s, h * channelCount * 2 );

      // Read the RLE data by channel.
      for (channel = 0; channel < 4; channel++) {
         stbi_uc *p;

         p = out+channel;
         if (channel >= channelCount) {
            // Fill this channel with default data.
            for (i = 0; i < pixelCount; i++, p += 4)
               *p = (channel == 3 ? 255 : 0);
         } else {
            // Read the RLE data.
            if (!stbi__psd_decode_rle(s, p, pixelCount)) {
               STBI_FREE(out);
               return stbi__errpuc("corrupt", "bad RLE data");
            }
         }
      }

   } else {
      // We're at the raw image data.  It's each channel in order (Red, Green, Blue, Alpha, ...)
      // where each channel consists of an 8-bit (or 16-bit) value for each pixel in the image.

      // Read the data by channel.
      for (channel = 0; channel < 4; channel++) {
         if (channel >= channelCount) {
            // Fill this channel with default data.
            if (bitdepth == 16 && bpc == 16) {
               stbi__uint16 *q = ((stbi__uint16 *) out) + channel;
               stbi__uint16 val = channel == 3 ? 65535 : 0;
               for (i = 0; i < pixelCount; i++, q += 4)
                  *q = val;
            } else {
               stbi_uc *p = out+channel;
               stbi_uc val = channel == 3 ? 255 : 0;
               for (i = 0; i < pixelCount; i++, p += 4)
                  *p = val;
            }
         } else {
            if (ri->bits_per_channel == 16) {    // output bpc
               stbi__uint16 *q = ((stbi__uint16 *) out) + channel;
               for (i = 0; i < pixelCount; i++, q += 4)
                  *q = (stbi__uint16) stbi__get16be(s);
            } else {
               stbi_uc *p = out+channel;
               if (bitdepth == 16) {  // input bpc
                  for (i = 0; i < pixelCount; i++, p += 4)
                     *p = (stbi_uc) (stbi__get16be(s) >> 8);
               } else {
                  for (i = 0; i < pixelCount; i++, p += 4)
                     *p = stbi__get8(s);
               }
            }
         }
      }
   }

   // remove weird white matte from PSD
   if (channelCount >= 4) {
      if (ri->bits_per_channel == 16) {
         for (i=0; i < w*h; ++i) {
            stbi__uint16 *pixel = (stbi__uint16 *) out + 4*i;
            if (pixel[3] != 0 && pixel[3] != 65535) {
               float a = pixel[3] / 65535.0f;
               float ra = 1.0f / a;
               float inv_a = 65535.0f * (1 - ra);
               pixel[0] = (stbi__uint16) (pixel[0]*ra + inv_a);
               pixel[1] = (stbi__uint16) (pixel[1]*ra + inv_a);
               pixel[2] = (stbi__uint16) (pixel[2]*ra + inv_a);
            }
         }
      } else {
         for (i=0; i < w*h; ++i) {
            unsigned char *pixel = out + 4*i;
            if (pixel[3] != 0 && pixel[3] != 255) {
               float a = pixel[3] / 255.0f;
               float ra = 1.0f / a;
               float inv_a = 255.0f * (1 - ra);
               pixel[0] = (unsigned char) (pixel[0]*ra + inv_a);
               pixel[1] = (unsigned char) (pixel[1]*ra + inv_a);
               pixel[2] = (unsigned char) (pixel[2]*ra + inv_a);
            }
         }
      }
   }

   // convert to desired output format
   if (req_comp && req_comp != 4) {
      if (ri->bits_per_channel == 16)
         out = (stbi_uc *) stbi__convert_format16((stbi__uint16 *) out, 4, req_comp, w, h);
      else
         out = stbi__convert_format(out, 4, req_comp, w, h);
      if (out == NULL) return out; // stbi__convert_format frees input on failure
   }

   if (comp) *comp = 4;
   *y = h;
   *x = w;

   return out;
}
#endif

// *************************************************************************************************
// GIF loader -- public domain by Jean-Marc Lienher -- simplified/shrunk by stb

#ifndef STBI_NO_GIF
typedef struct
{
   int w,h;
   stbi_uc *out;                 // output buffer (always 4 components)
   int flags, bgindex, ratio, transparent, eflags;
   stbi_uc *color_table;
   int parse, step;
   int lflags;
   int start_x, start_y;
   int max_x, max_y;
   int cur_x, cur_y;
   int line_size;
   int delay;
   stbi_uc suffix[4096 + 1]; // one extra slot as sentinel
   stbi__uint16 prefix[4096 + 1]; // one extra slot as sentinel
   stbi_uc  pal[256][3];
   stbi_uc lpal[256][3];
} stbi__gif;

static int stbi__gif_test_raw(stbi__context *s)
{
   int sz;
   if (stbi__get8(s) != 'G' || stbi__get8(s) != 'I' || stbi__get8(s) != 'F' || stbi__get8(s) != '8') return 0;
   sz = stbi__get8(s);
   if (sz != '9' && sz != '7') return 0;
   if (stbi__get8(s) != 'a') return 0;
   return 1;
}

static int stbi__gif_test(stbi__context *s)
{
   int r = stbi__gif_test_raw(s);
   stbi__rewind(s);
   return r;
}

static void stbi__gif_parse_colortable(stbi__context *s, stbi_uc pal[256][3], int num_entries)
{
   int i;
   for (i=0; i < num_entries; ++i) {
      pal[i][0] = stbi__get8(s);
      pal[i][1] = stbi__get8(s);
      pal[i][2] = stbi__get8(s);
   }
}

static int stbi__gif_header(stbi__context *s, stbi__gif *g, int *comp, int is_info)
{
   stbi_uc version;
   if (stbi__get8(s) != 'G' || stbi__get8(s) != 'I' || stbi__get8(s) != 'F' || stbi__get8(s) != '8')
      return stbi__err("not GIF", "Corrupt GIF");

   version = stbi__get8(s);
   if (version != '7' && version != '9')    return stbi__err("not GIF", "Corrupt GIF");
   if (stbi__get8(s) != 'a')                return stbi__err("not GIF", "Corrupt GIF");

   stbi__g_failure_reason = "";
   g->w = stbi__get16le(s);
   g->h = stbi__get16le(s);
   g->flags = stbi__get8(s);
   g->bgindex = stbi__get8(s);
   g->ratio = stbi__get8(s);
   g->transparent = -1;

   if (g->w > STBI_MAX_DIMENSIONS || g->h > STBI_MAX_DIMENSIONS)
      return stbi__err("too large","Very large image (corrupt?)");
   if (!g->w || !g->h)
      return stbi__err("zero pixels","Zero-pixel image");

   if (comp != 0) *comp = 4;  // can't actually tell whether it's 3 or 4 until we parse the comments

   if (is_info) return 1;

   if (g->flags & 0x80)
      stbi__gif_parse_colortable(s,g->pal, 2 << (g->flags & 7));
   else
      g->bgindex = -1; // no global color table -> bg color ignored

   return 1;
}

static int stbi__gif_info_raw(stbi__context *s, int *x, int *y, int *comp)
{
   stbi__gif* g = (stbi__gif*) stbi__malloc(sizeof(stbi__gif));
   if (!g) return stbi__err("outofmem", "Out of memory");
   if (!stbi__gif_header(s, g, comp, 1)) {
      STBI_FREE(g);
      stbi__rewind( s );
      return 0;
   }
   if (x) *x = g->w;
   if (y) *y = g->h;
   STBI_FREE(g);
   return 1;
}

static stbi_uc *stbi__process_gif_raster(stbi__context *s, stbi__gif *g)
{
   stbi_uc lzw_cs;
   stbi__int32 len, init_code;
   stbi__uint32 first;
   stbi__int32 codesize, codemask, avail, oldcode, bits, valid_bits, clear, cur;
   stbi_uc revbuf[4096];
   int revind;

   lzw_cs = stbi__get8(s);
   // GIF89a spec: cs should correspond to number of actual pixel values, but 1-bit
   // images need to signal 2. we don't support literals >8 bits, so legal range is
   // [2,8].
   if (lzw_cs < 2 || lzw_cs > 8) return stbi__errpuc("bad code size", "Corrupt GIF");
   clear = 1 << lzw_cs;
   first = 1;
   codesize = lzw_cs + 1;
   codemask = (1 << codesize) - 1;
   bits = 0;
   valid_bits = 0;
   for (init_code = 0; init_code < clear; init_code++) {
      g->prefix[init_code] = 0;
      g->suffix[init_code] = (stbi_uc)init_code;
   }

   // support no starting clear code
   avail = clear+2;
   oldcode = -1;

   len = 0;
   for(;;) {
      stbi__int32 code;
      while (valid_bits < codesize) {
         if (len == 0) {
            len = stbi__get8(s); // start new block
            if (len == 0)
               return g->out;
         }
         --len;
         bits |= (stbi__int32)stbi__get8(s) << valid_bits;
         valid_bits += 8;
      }

      code = bits & codemask;
      bits >>= codesize;
      valid_bits -= codesize;
      // @OPTIMIZE: is there some way we can accelerate the non-clear path?
      if (code == clear) {  // clear code
         codesize = lzw_cs + 1;
         codemask = (1 << codesize) - 1;
         avail = clear + 2;
         oldcode = -1;
         first = 0;
      } else if (code == clear + 1) { // end of stream code
         stbi__skip(s, len);
         while ((len = stbi__get8(s)) > 0)
            stbi__skip(s,len);
         return g->out;
      } else if (code <= avail) {
         if (first) {
            return stbi__errpuc("no clear code", "Corrupt GIF");
         }

         revind = 4096;
         cur = code;
         if (code == avail) { // self-reference case
            if (oldcode < 0)
               return stbi__errpuc("illegal code in raster", "Corrupt GIF");
            // chase oldcode to find its first character
            cur = oldcode;
            while (cur >= clear)
               cur = g->prefix[cur];
            // add the first character at the end of revbuf; consumes 1 slot
            revbuf[--revind] = (stbi_uc)cur;
            cur = oldcode;
         }
         // walk linked list of prefixes to emit bytes in reverse order to revbuf
         // safe: longest chain possible can't contain more than 4096 - (clear + 2) <= 4094 bytes,
         // since every code below clear+2 terminates the chain and any code above has a
         // "prefix" link to a lower-numbered code
         for (; cur >= clear; cur = g->prefix[cur])
            revbuf[--revind] = g->suffix[cur];

         // one final slot in revbuf: still guaranteed to be <=4096 bytes, so revind >= 0 at the end
         revbuf[--revind] = (stbi_uc)cur;
         if (oldcode >= 0) {
            g->prefix[avail] = (stbi__uint16)oldcode;
            g->suffix[avail] = (stbi_uc)cur;
            if (avail < 4096) { // increment avail unless dict is already full
               ++avail;
               if (avail > codemask && avail < 4096) {
                  codesize++;
                  codemask = (1 << codesize) - 1;
               }
            }
         }
         oldcode = code;

         // turn decoded bytes into pixels
         for (; revind < 4096 && g->cur_y < g->max_y; ++revind) {
            stbi_uc col = revbuf[revind];
            if (col != g->transparent) {
               stbi_uc *c = &g->color_table[col * 3];
               stbi_uc *p = &g->out[g->cur_x + g->cur_y];
               p[0] = c[0];
               p[1] = c[1];
               p[2] = c[2];
               p[3] = 255;
            }
            g->cur_x += 4;

            if (g->cur_x >= g->max_x) {
               g->cur_x = g->start_x;
               g->cur_y += g->step;

               while (g->cur_y >= g->max_y && g->parse > 0) {
                  g->step = (1 << g->parse) * g->line_size;
                  g->cur_y = g->start_y + (g->step >> 1);
                  --g->parse;
               }
            }
         }
      } else {
         return stbi__errpuc("illegal code in raster", "Corrupt GIF");
      }
   }
}

// this function is designed to support animated gifs, although stb_image doesn't support it
// two back is the image from two frames ago, used for a very specific disposal format
static stbi_uc *stbi__gif_load_next(stbi__context *s, stbi__gif *g, int *comp, int req_comp, stbi_uc *saved)
{
   int dispose, first_frame;
   int x, y, w, h;
   STBI_NOTUSED(req_comp);

   // on first frame, any non-written pixels get the background colour (non-transparent)
   first_frame = 0;
   if (g->out == 0) {
      if (!stbi__gif_header(s, g, comp,0)) return 0; // stbi__g_failure_reason set by stbi__gif_header
      if (!stbi__mad3sizes_valid(4, g->w, g->h, 0))
         return stbi__errpuc("too large", "GIF image is too large");
      g->out = (stbi_uc *) stbi__malloc(4 * g->w * g->h);
      if (!g->out)
         return stbi__errpuc("outofmem", "Out of memory");

      first_frame = 1;
      memset(g->out, 0, 4 * g->w * g->h); // clear to transparent
   } else {
      // second frame - how do we dispose of the previous one?
      dispose = (g->eflags & 0x1C) >> 2;
      if ((dispose == 3) && !saved) {
         dispose = 2; // if I don't have an image to revert back to, default to the old background
      }

      if (dispose == 3) { // use previous graphic
         for (y = g->start_y; y < g->max_y; y += g->line_size) {
            memcpy(&g->out[y + g->start_x], &saved[y + g->start_x], g->max_x - g->start_x);
         }
      } else if (dispose == 2) { // use background color
         for (y = g->start_y; y < g->max_y; y += g->line_size) {
            stbi_uc bg[4] = { 0, 0, 0, 0 };

            if (g->bgindex >= 0 && g->transparent < 0) {
               memcpy(bg, g->pal[g->bgindex], 3);
               bg[3] = 255;
            }
            for (x = g->start_x; x < g->max_x; ++x)
               g->out[y + x] = bg[x & 3];
         }
      } else {
         // This is a non-disposal case either way, just leave the pixels as they are.
      }
   }

   for (;;) {
      int tag = stbi__get8(s);
      switch (tag) {
         case 0x2C: /* Image Descriptor */
         {
            x = stbi__get16le(s);
            y = stbi__get16le(s);
            w = stbi__get16le(s);
            h = stbi__get16le(s);
            if (((x + w) > (g->w)) || ((y + h) > (g->h)))
               return stbi__errpuc("bad Image Descriptor", "Corrupt GIF");

            g->line_size = g->w * 4;
            g->start_x = x * 4;
            g->start_y = y * g->line_size;
            g->max_x   = g->start_x + w * 4;
            g->max_y   = g->start_y + h * g->line_size;
            g->cur_x   = g->start_x;
            g->cur_y   = g->start_y;

            // if the width of the specified rectangle is 0, that means
            // we may not see *any* pixels or the image is malformed;
            // to make sure this is caught, move the current y down to
            // max_y (which is what out_gif_code checks).
            if (w == 0)
               g->cur_y = g->max_y;

            g->lflags = stbi__get8(s);

            if (g->lflags & 0x40) {
               g->step = 8 * g->line_size; // first interlaced spacing
               g->parse = 3;
            } else {
               g->step = g->line_size;
               g->parse = 0;
            }

            if (g->lflags & 0x80) {
               stbi__gif_parse_colortable(s,g->lpal, 2 << (g->lflags & 7));
               g->color_table = (stbi_uc *) g->lpal;
            } else if (g->flags & 0x80) {
               g->color_table = (stbi_uc *) g->pal;
            } else
               return stbi__errpuc("missing color table", "Corrupt GIF");

            // if we have a background color set and no transparent color, first frame should clear to background
            // first frame needs to initialize the image
            if (first_frame && g->bgindex >= 0 && g->transparent < 0) {
               stbi_uc bg[4] = { 0, 0, 0, 255 };
               for (x = 0; x < 3; ++x)
                  bg[x] = g->pal[g->bgindex][x];
               for (x = 0; x < g->h * g->line_size; ++x)
                  g->out[x] = bg[x & 3];
            }

            return stbi__process_gif_raster(s, g);
         }

         case 0x21: // Comment Extension.
         {
            int len;
            int ext = stbi__get8(s);
            if (ext == 0xF9) { // Graphic Control Extension.
               len = stbi__get8(s);
               if (len == 4) {
                  g->eflags = stbi__get8(s);
                  g->delay = 10 * stbi__get16le(s); // delay - 1/100th of a second, saving as 1/1000ths.

                  g->transparent = stbi__get8(s);
                  if ((g->eflags & 0x01) == 0)
                     g->transparent = -1;
               } else {
                  stbi__skip(s, len);
                  break;
               }
            }
            while ((len = stbi__get8(s)) != 0) {
               stbi__skip(s, len);
            }
            break;
         }

         case 0x3B: // gif stream termination code
            return (stbi_uc *) s; // using '1' causes warning on some compilers

         default:
            return stbi__errpuc("unknown code", "Corrupt GIF");
      }
   }
}

typedef struct stbi__gif_frame_hdr {
   struct stbi__gif_frame_hdr *prev; // pointer to previous frame
   int delay;
   // pixel data follows after hdr in same allocation
} stbi__gif_frame_hdr;

static void *stbi__load_gif_main(stbi__context *s, int **delays, int *x, int *y, int *z, int *comp, int req_comp)
{
   int ok = 1;
   int layers = 0;
   int stride = 0;
   int totalbytes = 0;
   int i;
   stbi_uc *out = NULL;
   stbi_uc *saved_pixels = NULL;
   stbi__gif_frame_hdr *frames = NULL, *frame;
   stbi__gif *g;

   // make sure we initialize everything that is passed in so we have defined values if we return
   *x = 0;
   *y = 0;
   *z = 0;
   *comp = 0;
   if (delays)
      *delays = NULL;

   if (!stbi__gif_test(s))
      return stbi__errpuc("not GIF", "Image is not a GIF.");

   g = (stbi__gif *) stbi__malloc(sizeof(*g));
   if (!g)
      return stbi__errpuc("outofmem", "Out of memory");
   memset(g, 0, sizeof(*g));

   for (;;) {
      stbi_uc *pixels = stbi__gif_load_next(s, g, comp, req_comp, saved_pixels);
      if (!pixels) {
         ok = 0;
         break;
      }
      if (pixels == (stbi_uc*)s) // end of animated gif marker
         break;

      *x = g->w;
      *y = g->h;
      stride = g->w * g->h * 4;

      // we ensure g.w > 0, g.h > 0; that means totalbytes > 0 and this check
      // also guarantees that layers doesn't overflow
      if (!stbi__addints_valid(totalbytes, stride)) {
         ok = stbi__err("toobig", "Too many bytes in decoded GIF");
         break;
      }
      totalbytes += stride;

      // allocate this frame
      frame = (stbi__gif_frame_hdr *)stbi__malloc_mad3(g->w, g->h, 4, sizeof(*frame));
      if (!frame) {
         ok = stbi__err("outofmem", "Out of memory");
         break;
      }

      frame->prev = frames;
      frame->delay = g->delay;
      memcpy(frame + 1, pixels, stride); // pixels go right after frame data
      frames = frame;
      ++layers;

      // if this frame is not in "restore to previous" disposal mode (which "un-paints" it),
      // it becomes the next reference frame
      if ((g->eflags & 0x1c) != 0x0c)
         saved_pixels = (stbi_uc *) (frame + 1);
   }

   // free temp decode buffer
   STBI_FREE(g->out);

   // allocate output space
   if (ok) {
      if (delays) {
         *delays = (int *) stbi__malloc_mad2(layers, sizeof(int), 0);
         ok &= *delays != NULL;
      }

      if (ok) {
         out = (stbi_uc *) stbi__malloc_mad2(layers, stride, 0);
         ok &= out != NULL;
      }
   }

   // move all frames over, then free them
   for (i = layers - 1; i >= 0; --i) {
      if (delays && *delays)
         (*delays)[i] = frames->delay;
      if (out) {
         memcpy(out + i*stride, frames + 1, stride);
         if (stbi__vertically_flip_on_load) {
            stbi__vertical_flip(out + i*stride, g->w, g->h, 4);
         }
      }

      frame = frames->prev;
      STBI_FREE(frames); // free current frame
      frames = frame;
   }

   // do the final conversion after loading everything
   if (out && req_comp && req_comp != 4)
      out = stbi__convert_format(out, 4, req_comp, g->w, layers * g->h);

   // if conversion failed, also free delays
   if (!out && delays && *delays) {
      STBI_FREE(*delays);
      *delays = NULL;
   }

   STBI_FREE(g);
   *z = layers;
   return out;
}

static void *stbi__gif_load(stbi__context *s, int *x, int *y, int *comp, int req_comp, stbi__result_info *ri)
{
   stbi_uc *u = 0;
   stbi__gif *g = (stbi__gif *) stbi__malloc(sizeof(*g));
   if (!g)
      return stbi__errpuc("outofmem", "Out of memory");

   memset(g, 0, sizeof(*g));

   STBI_NOTUSED(ri);

   u = stbi__gif_load_next(s, g, comp, req_comp, 0);
   if (u == (stbi_uc *) s) u = 0;  // end of animated gif marker
   if (u) {
      *x = g->w;
      *y = g->h;

      // moved conversion to after successful load so that the same
      // can be done for multiple frames.
      if (req_comp && req_comp != 4)
         u = stbi__convert_format(u, 4, req_comp, g->w, g->h);
   } else if (g->out) {
      // if there was an error and we allocated an image buffer, free it!
      STBI_FREE(g->out);
   }
   STBI_FREE(g);

   return u;
}

static int stbi__gif_info(stbi__context *s, stbi_info_res *res)
{
   if (stbi__gif_info_raw(s,&res->x,&res->y,&res->comp)) {
      res->type = STBI_type_gif;
      return 1;
   }
   return 0;
}
#endif

// *************************************************************************************************
// Radiance RGBE HDR loader
// originally by Nicolas Schulz
#ifndef STBI_NO_HDR
static int stbi__hdr_test_core(stbi__context *s, const char *signature)
{
   int i;
   for (i=0; signature[i]; ++i)
      if (stbi__get8(s) != signature[i])
          return 0;
   stbi__rewind(s);
   return 1;
}

static int stbi__hdr_test(stbi__context* s)
{
   int r = stbi__hdr_test_core(s, "#?RADIANCE\n");
   stbi__rewind(s);
   if(!r) {
       r = stbi__hdr_test_core(s, "#?RGBE\n");
       stbi__rewind(s);
   }
   return r;
}

#define STBI__HDR_BUFLEN  1024
static char *stbi__hdr_gettoken(stbi__context *z, char *buffer)
{
   int len=0;
   char c = '\0';

   c = (char) stbi__get8(z);

   while (!stbi__at_eof(z) && c != '\n') {
      buffer[len++] = c;
      if (len == STBI__HDR_BUFLEN-1) {
         // flush to end of line
         while (!stbi__at_eof(z) && stbi__get8(z) != '\n')
            ;
         break;
      }
      c = (char) stbi__get8(z);
   }

   buffer[len] = 0;
   return buffer;
}

static void stbi__hdr_makelut(float explut[256], int req_comp)
{
   int k;

   explut[0] = 0.0f; // exponent 0 always gives 0.0f
   for (k = 1; k < 256; ++k) {
      explut[k] = (float) ldexp(1.0, k - (128 + 8));
      // when req_comp <= 2, we convert to grayscale instead by averaging the three channels;
      // fold the /3 into the scale factor
      if (req_comp <= 2) explut[k] /= 3.f;
   }
}

static void stbi__hdr_convert(float *output, stbi_uc *input, int req_comp, float explut[256])
{
   float scale = explut[input[3]];
   if (req_comp <= 2) {
      output[0] = (input[0] + input[1] + input[2] + 1.5f) * scale;
      if (req_comp == 2) output[1] = 1;
   } else {
      output[0] = (input[0] + 0.5f) * scale;
      output[1] = (input[1] + 0.5f) * scale;
      output[2] = (input[2] + 0.5f) * scale;
      if (req_comp == 4) output[3] = 1;
   }
}

static int stbi__hdr_load_pixels(stbi__context *s, float *hdr_data, int width, int height, int req_comp, int isrle, stbi_uc *scanline)
{
   int x,y,k;
   stbi_uc rgbe[4];
   stbi_uc count,value;
   float explut[256];

   stbi__hdr_makelut(explut, req_comp);

   // image data is stored as some number of scanlines
   for (y = 0; y < height; ++y) {
      rgbe[0] = stbi__get8(s);
      rgbe[1] = stbi__get8(s);
      rgbe[2] = stbi__get8(s);
      rgbe[3] = stbi__get8(s);
      if (!isrle || rgbe[0] != 2 || rgbe[1] != 2 || (rgbe[2] & 0x80)) {
         // data is not RLE, this was the first pixel
         isrle = 0;
         x = 0;
         for (;;) {
            stbi__hdr_convert(hdr_data+(y*width + x)*req_comp, rgbe, req_comp, explut);
            ++x;
            if (x >= width) break;
            rgbe[0] = stbi__get8(s);
            rgbe[1] = stbi__get8(s);
            rgbe[2] = stbi__get8(s);
            rgbe[3] = stbi__get8(s);
         }
         continue;
      }
      if (((rgbe[2] << 8) | rgbe[3]) != width) return stbi__err("invalid decoded scanline length", "corrupt HDR");

      for (k = 0; k < 4; ++k) {
         x = 0;
         while (x < width) {
            count = stbi__get8(s);
            if (count > 128) {
               // Run
               value = stbi__get8(s);
               count -= 128;
               if (count == 0 || width - x < count) return stbi__err("corrupt", "bad RLE data in HDR");
               while (count--) {
                  scanline[x*4 + k] = value;
                  ++x;
               }
            } else {
               // Dump
               if (count == 0 || width - x < count) return stbi__err("corrupt", "bad RLE data in HDR");
               while (count--) {
                  scanline[x*4 + k] = stbi__get8(s);
                  ++x;
               }
            }
         }
      }
      for (x=0; x < width; ++x)
         stbi__hdr_convert(hdr_data+(y*width + x)*req_comp, scanline + x*4, req_comp, explut);
   }

   return 1;
}

static float *stbi__hdr_load(stbi__context *s, int *x, int *y, int *comp, int req_comp, stbi__result_info *ri)
{
   char buffer[STBI__HDR_BUFLEN];
   char *token;
   int valid = 0;
   int width, height;
   stbi_uc *scanline = NULL;
   float *hdr_data;
   int isrle;
   const char *headerToken;
   STBI_NOTUSED(ri);

   if (req_comp < 0 || req_comp > 4)
      return stbi__errpf("bad req_comp", "Invalid number of required components");

   // Check identifier
   headerToken = stbi__hdr_gettoken(s,buffer);
   if (strcmp(headerToken, "#?RADIANCE") != 0 && strcmp(headerToken, "#?RGBE") != 0)
      return stbi__errpf("not HDR", "Corrupt HDR image");

   // Parse header
   for(;;) {
      token = stbi__hdr_gettoken(s,buffer);
      if (token[0] == 0) break;
      if (strcmp(token, "FORMAT=32-bit_rle_rgbe") == 0) valid = 1;
   }

   if (!valid)    return stbi__errpf("unsupported format", "Unsupported HDR format");

   // Parse width and height
   // can't use sscanf() if we're not using stdio!
   token = stbi__hdr_gettoken(s,buffer);
   if (strncmp(token, "-Y ", 3))  return stbi__errpf("unsupported data layout", "Unsupported HDR format");
   token += 3;
   height = (int) strtol(token, &token, 10);
   while (*token == ' ') ++token;
   if (strncmp(token, "+X ", 3))  return stbi__errpf("unsupported data layout", "Unsupported HDR format");
   token += 3;
   width = (int) strtol(token, NULL, 10);

   if (width <= 0 || width > STBI_MAX_DIMENSIONS || height <= 0 || height > STBI_MAX_DIMENSIONS) {
      return stbi__errpf("invalid size","Invalid image size (corrupt?)");
   }

   *x = width;
   *y = height;

   if (comp) *comp = 3;
   if (req_comp == 0) req_comp = 3;

   if (!stbi__mad4sizes_valid(width, height, req_comp, sizeof(float), 0))
      return stbi__errpf("too large", "HDR image is too large");

   // Read data
   hdr_data = (float *) stbi__malloc_mad4(width, height, req_comp, sizeof(float), 0);
   if (!hdr_data)
      return stbi__errpf("outofmem", "Out of memory");

   // for sizes where it's legal, assume RLE unless proven otherwise
   isrle = (width >= 8 && width < 32768);
   if (isrle) {
      scanline = (stbi_uc *) stbi__malloc_mad2(width, 4, 0);
      if (!scanline) {
         STBI_FREE(hdr_data);
         return stbi__errpf("outofmem", "Out of memory");
      }
   }

   if (!stbi__hdr_load_pixels(s, hdr_data, width, height, req_comp, isrle, scanline))
   {
      STBI_FREE(hdr_data);
      hdr_data = NULL;
   }

   if (scanline)
      STBI_FREE(scanline);

   return hdr_data;
}

static int stbi__hdr_info(stbi__context *s, stbi_info_res *res)
{
   char buffer[STBI__HDR_BUFLEN];
   char *token;
   int valid = 0, x, y;

   if (stbi__hdr_test(s) == 0) {
       stbi__rewind( s );
       return 0;
   }

   for(;;) {
      token = stbi__hdr_gettoken(s,buffer);
      if (token[0] == 0) break;
      if (strcmp(token, "FORMAT=32-bit_rle_rgbe") == 0) valid = 1;
   }

   if (!valid) {
       stbi__rewind( s );
       return 0;
   }
   token = stbi__hdr_gettoken(s,buffer);
   if (strncmp(token, "-Y ", 3)) {
       stbi__rewind( s );
       return 0;
   }
   token += 3;
   y = (int) strtol(token, &token, 10);
   while (*token == ' ') ++token;
   if (strncmp(token, "+X ", 3)) {
       stbi__rewind( s );
       return 0;
   }
   token += 3;
   x = (int) strtol(token, NULL, 10);

   res->type = STBI_type_hdr;
   res->x = x;
   res->y = y;
   res->comp = 3;
   res->is_hdr = 1;
   return 1;
}
#endif // STBI_NO_HDR

#ifndef STBI_NO_BMP
static int stbi__bmp_info(stbi__context *s, stbi_info_res *res)
{
   void *p;
   stbi__bmp_data info;

   info.all_a = 255;
   p = stbi__bmp_parse_header(s, &info);
   if (p == NULL) {
      stbi__rewind( s );
      return 0;
   }
   res->type = STBI_type_bmp;
   res->x = s->img_x;
   res->y = s->img_y;
   if (info.bpp == 24 && info.ma == 0xff000000)
      res->comp = 3;
   else
      res->comp = info.ma ? 4 : 3;
   return 1;
}
#endif

#ifndef STBI_NO_PSD
static int stbi__psd_info(stbi__context *s, stbi_info_res *res)
{
   int channelCount, depth, x, y;
   if (stbi__get32be(s) != 0x38425053) {
       stbi__rewind( s );
       return 0;
   }
   if (stbi__get16be(s) != 1) {
       stbi__rewind( s );
       return 0;
   }
   stbi__skip(s, 6);
   channelCount = stbi__get16be(s);
   if (channelCount < 0 || channelCount > 16) {
       stbi__rewind( s );
       return 0;
   }
   y = stbi__get32be(s);
   x = stbi__get32be(s);
   depth = stbi__get16be(s);
   if (depth != 8 && depth != 16) {
       stbi__rewind( s );
       return 0;
   }
   if (stbi__get16be(s) != 3) {
       stbi__rewind( s );
       return 0;
   }
   res->type = STBI_type_psd;
   res->x = x;
   res->y = y;
   res->comp = 4;
   res->is_16_bit = depth == 16;
   return 1;
}
#endif

// *************************************************************************************************
// Portable Gray Map and Portable Pixel Map loader
// by Ken Miller
//
// PGM: http://netpbm.sourceforge.net/doc/pgm.html
// PPM: http://netpbm.sourceforge.net/doc/ppm.html

#ifndef STBI_NO_PNM

static int      stbi__pnm_test(stbi__context *s)
{
   char p, t;
   p = (char) stbi__get8(s);
   t = (char) stbi__get8(s);
   if (p != 'P' || (t != '2' && t != '3' && t != '5' && t != '6')) {
       stbi__rewind( s );
       return 0;
   }
   return 1;
}

static int stbi__pnm_isspace(char c)
{
   return c == ' ' || c == '\t' || c == '\n' || c == '\v' || c == '\f' || c == '\r';
}

static void stbi__pnm_skip_whitespace(stbi__context *s, char *c)
{
   for (;;) {
      while (!stbi__at_eof(s) && stbi__pnm_isspace(*c))
         *c = (char) stbi__get8(s);

      if (stbi__at_eof(s) || *c != '#')
         break;

      while (!stbi__at_eof(s) && *c != '\n' && *c != '\r' )
         *c = (char) stbi__get8(s);
   }
}

static int stbi__pnm_getinteger(stbi__context *s, char *c)
{
   int value = 0;

   while (!stbi__at_eof(s) && *c >= '0' && *c <= '9') {
      value = value*10 + (*c - '0');
      *c = (char) stbi__get8(s);
      if((value > 214748364) || (value == 214748364 && *c > '7'))
          return stbi__err("integer parse overflow", "Parsing an integer in the PPM overflowed a 32-bit int");
   }

   return value;
}

static int stbi__pnm_info_internal(stbi__context *s, int *x, int *y, int *comp, int *maxv, int *isascii)
{
   int dummy;
   char c, p, t;

   if (!x) x = &dummy;
   if (!y) y = &dummy;
   if (!comp) comp = &dummy;
   if (!isascii) isascii = &dummy;

   stbi__rewind(s);
   *isascii = 0;

   // Get identifier
   p = (char) stbi__get8(s);
   t = (char) stbi__get8(s);
   if (p != 'P' || (t != '2' && t != '3' && t != '5' && t != '6')) {
       stbi__rewind(s);
       return 0;
   }

   *comp = (t == '3' || t == '6') ? 3 : 1;  // '2'/'5' is 1-component .pgm; '3'/'6' is 3-component .ppm
   *isascii = t == '2' || t == '3';

   c = (char) stbi__get8(s);
   stbi__pnm_skip_whitespace(s, &c);

   *x = stbi__pnm_getinteger(s, &c); // read width
   if(*x == 0)
       return stbi__err("invalid width", "PPM image header had zero or overflowing width");
   stbi__pnm_skip_whitespace(s, &c);

   *y = stbi__pnm_getinteger(s, &c); // read height
   if (*y == 0)
       return stbi__err("invalid width", "PPM image header had zero or overflowing width");
   stbi__pnm_skip_whitespace(s, &c);

   *maxv = stbi__pnm_getinteger(s, &c);  // read max value
   if (*maxv == 0)
       return stbi__err("invalid maxv", "PPM image header had zero maxv");
   else if (*maxv > 65535)
      return stbi__err("max value > 65535", "PPM image supports only 8-bit and 16-bit images");
   else if (*maxv > 255)
      return 16;
   else
      return 8;
}

static void *stbi__pnm_load(stbi__context *s, int *x, int *y, int *comp, int req_comp, stbi__result_info *ri)
{
   stbi_uc *out;
   int i, maxv, expected_maxv, nvals, isascii;
   int bpv; // bytes per value

   ri->bits_per_channel = stbi__pnm_info_internal(s, (int *)&s->img_x, (int *)&s->img_y, (int *)&s->img_n, &maxv, &isascii);
   if (ri->bits_per_channel == 0)
      return 0;

   if (s->img_y > STBI_MAX_DIMENSIONS) return stbi__errpuc("too large","Very large image (corrupt?)");
   if (s->img_x > STBI_MAX_DIMENSIONS) return stbi__errpuc("too large","Very large image (corrupt?)");

   *x = s->img_x;
   *y = s->img_y;
   if (comp) *comp = s->img_n;

   bpv = ri->bits_per_channel / 8;

   if (!stbi__mad4sizes_valid(s->img_n, s->img_x, s->img_y, bpv, 0))
      return stbi__errpuc("too large", "PNM too large");

   out = (stbi_uc *) stbi__malloc_mad4(s->img_n, s->img_x, s->img_y, bpv, 0);
   if (!out) return stbi__errpuc("outofmem", "Out of memory");
   nvals = s->img_n * s->img_x * s->img_y;
   if (!isascii) {
      if (!stbi__getn(s, out, nvals * bpv)) {
         STBI_FREE(out);
         return stbi__errpuc("bad PNM", "PNM file truncated");
      }
   } else {
      char c = (char) stbi__get8(s);
      for (i = 0; i < nvals; ++i) {
         int val;
         stbi__pnm_skip_whitespace(s, &c);
         val = stbi__pnm_getinteger(s, &c);
         if (val < 0) {
            STBI_FREE(out);
            return NULL; // error already set
         }
         if (val > maxv) val = maxv - 1;
         if (bpv == 1)
            out[i] = (stbi_uc)val;
         else {
            out[i*2 + 0] = (stbi_uc)(val >> 8); // BE to match binary reader, fixed up below
            out[i*2 + 1] = (stbi_uc)val;
         }
      }
   }

   // expected_maxv conversion
   expected_maxv = (bpv == 1) ? 255 : 65535;
   if (bpv == 2) {
      stbi__uint16* out16 = (stbi__uint16 *) out;
      for (i = 0; i < nvals; ++i) {
         stbi__uint32 val = (out[i*2 + 0] << 8) + out[i*2 + 1]; // BE
         if (maxv != expected_maxv) {
            if (val >= (stbi__uint32)maxv) val = maxv - 1;
            val = (val * expected_maxv) / maxv;
         }
         out16[i] = (stbi__uint16)val;
      }
   } else if (maxv != expected_maxv) {
      for (i = 0; i < nvals; ++i) {
         int val = out[i];
         if (val >= maxv) val = maxv - 1;
         out[i] = (stbi_uc)((val * expected_maxv) / maxv);
      }
   }

   if (req_comp && req_comp != s->img_n) {
      if (bpv == 2) {
         out = (stbi_uc *) stbi__convert_format16((stbi__uint16 *) out, s->img_n, req_comp, s->img_x, s->img_y);
      } else {
         out = stbi__convert_format(out, s->img_n, req_comp, s->img_x, s->img_y);
      }
   }
   return out;
}

static int stbi__pnm_info(stbi__context *s, stbi_info_res *res)
{
   int maxv;
   int bits = stbi__pnm_info_internal(s, &res->x, &res->y, &res->comp, &maxv, NULL);
   if (bits) {
      res->type = STBI_type_pnm;
      res->is_16_bit = bits == 16;
      return 1;
   } else {
      return 0;
   }
}
#endif

static stbi_info_res stbi__info2_main(stbi__context *s)
{
   stbi_info_res res;
   memset(&res, 0, sizeof(res));

   #ifndef STBI_NO_JPEG
   if (stbi__jpeg_info(s, &res)) return res;
   #endif

   #ifndef STBI_NO_PNG
   if (stbi__png_info(s, &res)) return res;
   #endif

   #ifndef STBI_NO_GIF
   if (stbi__gif_info(s, &res)) return res;
   #endif

   #ifndef STBI_NO_BMP
   if (stbi__bmp_info(s, &res)) return res;
   #endif

   #ifndef STBI_NO_PSD
   if (stbi__psd_info(s, &res)) return res;
   #endif

   #ifndef STBI_NO_PNM
   if (stbi__pnm_info(s, &res)) return res;
   #endif

   #ifndef STBI_NO_HDR
   if (stbi__hdr_info(s, &res)) return res;
   #endif

   // test tga last because it's a crappy test!
   #ifndef STBI_NO_TGA
   if (stbi__tga_info(s, &res)) return res;
   #endif

   res.type = STBI_type_unsupported;
   stbi__err("unknown image type", "Image not of any known type, or corrupt");
   return res;
}

static int stbi__info_main(stbi__context *s, int *x, int *y, int *comp)
{
   stbi_info_res res = stbi__info2_main(s);
   if (res.type == STBI_type_unsupported) return 0;
   if (x) *x = res.x;
   if (y) *y = res.y;
   if (comp) *comp = res.comp;
   return 1;
}

#ifndef STBI_NO_STDIO
STBIDEF int stbi_info(char const *filename, int *x, int *y, int *comp)
{
    FILE *f = stbi__fopen(filename, "rb");
    int result;
    if (!f) return stbi__err("can't fopen", "Unable to open file");
    result = stbi_info_from_file(f, x, y, comp);
    fclose(f);
    return result;
}

STBIDEF int stbi_info_from_file(FILE *f, int *x, int *y, int *comp)
{
   int r;
   stbi__context s;
   long pos = ftell(f);
   stbi__start_file(&s, f);
   r = stbi__info_main(&s,x,y,comp);
   fseek(f,pos,SEEK_SET);
   return r;
}

STBIDEF stbi_info_res stbi_info2(char const *filename)
{
   stbi_info_res res;
   FILE *f = stbi__fopen(filename, "rb");
   if (!f) {
      stbi__err("can't fopen", "Unable to open file");
      memset(&res,0,sizeof(res));
      return res;
   }
   res = stbi_info2_from_file(f);
   fclose(f);
   return res;
}

STBIDEF stbi_info_res stbi_info2_from_file(FILE *f)
{
   stbi_info_res res;
   stbi__context s;
   long pos = ftell(f);
   stbi__start_file(&s, f);
   res = stbi__info2_main(&s);
   fseek(f,pos,SEEK_SET);
   return res;
}

STBIDEF int stbi_is_16_bit(char const *filename)
{
    FILE *f = stbi__fopen(filename, "rb");
    int result;
    if (!f) return stbi__err("can't fopen", "Unable to open file");
    result = stbi_is_16_bit_from_file(f);
    fclose(f);
    return result;
}

STBIDEF int stbi_is_16_bit_from_file(FILE *f)
{
   stbi_info_res r;
   stbi__context s;
   long pos = ftell(f);
   stbi__start_file(&s, f);
   r = stbi__info2_main(&s);
   stbi__stop(&s);
   fseek(f,pos,SEEK_SET);
   return r.type != STBI_type_unsupported && r.is_16_bit;
}
#endif // !STBI_NO_STDIO

STBIDEF int stbi_info_from_memory(stbi_uc const *buffer, int len, int *x, int *y, int *comp)
{
   stbi__context s;
   stbi__start_mem(&s,buffer,len);
   return stbi__info_main(&s,x,y,comp);
}

STBIDEF int stbi_info_from_callbacks(stbi_io_callbacks const *c, void *user, int *x, int *y, int *comp)
{
   int result;
   stbi__context s;
   stbi__start_callbacks(&s, (stbi_io_callbacks *) c, user);
   result = stbi__info_main(&s,x,y,comp);
   stbi__stop(&s);
   return result;
}

STBIDEF stbi_info_res stbi_info2_from_memory(stbi_uc const *buffer, int len)
{
   stbi__context s;
   stbi__start_mem(&s,buffer,len);
   return stbi__info2_main(&s);
}

STBIDEF stbi_info_res stbi_info2_from_callbacks(stbi_io_callbacks const *c, void *user)
{
   stbi__context s;
   stbi__start_callbacks(&s, (stbi_io_callbacks *) c, user);
   return stbi__info2_main(&s);
}

STBIDEF int stbi_is_16_bit_from_memory(stbi_uc const *buffer, int len)
{
   stbi__context s;
   stbi_info_res r;
   stbi__start_mem(&s,buffer,len);
   r = stbi__info2_main(&s);
   return r.type != STBI_type_unsupported && r.is_16_bit;
}

STBIDEF int stbi_is_16_bit_from_callbacks(stbi_io_callbacks const *c, void *user)
{
   stbi__context s;
   stbi_info_res r;
   stbi__start_callbacks(&s, (stbi_io_callbacks *) c, user);
   r = stbi__info2_main(&s);
   stbi__stop(&s);
   return r.type != STBI_type_unsupported && r.is_16_bit;
}

#endif // STB_IMAGE_IMPLEMENTATION

/*
   revision history:
      2.23  (2019-08-11) fix clang static analysis warning
      2.22  (2019-03-04) gif fixes, fix warnings
      2.21  (2019-02-25) fix typo in comment
      2.20  (2019-02-07) support utf8 filenames in Windows; fix warnings and platform ifdefs
      2.19  (2018-02-11) fix warning
      2.18  (2018-01-30) fix warnings
      2.17  (2018-01-29) bugfix, 1-bit BMP, 16-bitness query, fix warnings
      2.16  (2017-07-23) all functions have 16-bit variants; optimizations; bugfixes
      2.15  (2017-03-18) fix png-1,2,4; all Imagenet JPGs; no runtime SSE detection on GCC
      2.14  (2017-03-03) remove deprecated STBI_JPEG_OLD; fixes for Imagenet JPGs
      2.13  (2016-12-04) experimental 16-bit API, only for PNG so far; fixes
      2.12  (2016-04-02) fix typo in 2.11 PSD fix that caused crashes
      2.11  (2016-04-02) 16-bit PNGS; enable SSE2 in non-gcc x64
                         RGB-format JPEG; remove white matting in PSD;
                         allocate large structures on the stack;
                         correct channel count for PNG & BMP
      2.10  (2016-01-22) avoid warning introduced in 2.09
      2.09  (2016-01-16) 16-bit TGA; comments in PNM files; STBI_REALLOC_SIZED
      2.20  (2019-02-07) support utf8 filenames in Windows; fix warnings and platform ifdefs
      2.19  (2018-02-11) fix warning
      2.18  (2018-01-30) fix warnings
      2.17  (2018-01-29) change sbti__shiftsigned to avoid clang -O2 bug
                         1-bit BMP
                         *_is_16_bit api
                         avoid warnings
      2.16  (2017-07-23) all functions have 16-bit variants;
                         STBI_NO_STDIO works again;
                         compilation fixes;
                         fix rounding in unpremultiply;
                         optimize vertical flip;
                         disable raw_len validation;
                         documentation fixes
      2.15  (2017-03-18) fix png-1,2,4 bug; now all Imagenet JPGs decode;
                         warning fixes; disable run-time SSE detection on gcc;
                         uniform handling of optional "return" values;
                         thread-safe initialization of zlib tables
      2.14  (2017-03-03) remove deprecated STBI_JPEG_OLD; fixes for Imagenet JPGs
      2.13  (2016-11-29) add 16-bit API, only supported for PNG right now
      2.12  (2016-04-02) fix typo in 2.11 PSD fix that caused crashes
      2.11  (2016-04-02) allocate large structures on the stack
                         remove white matting for transparent PSD
                         fix reported channel count for PNG & BMP
                         re-enable SSE2 in non-gcc 64-bit
                         support RGB-formatted JPEG
                         read 16-bit PNGs (only as 8-bit)
      2.10  (2016-01-22) avoid warning introduced in 2.09 by STBI_REALLOC_SIZED
      2.09  (2016-01-16) allow comments in PNM files
                         16-bit-per-pixel TGA (not bit-per-component)
                         info() for TGA could break due to .hdr handling
                         info() for BMP to shares code instead of sloppy parse
                         can use STBI_REALLOC_SIZED if allocator doesn't support realloc
                         code cleanup
      2.08  (2015-09-13) fix to 2.07 cleanup, reading RGB PSD as RGBA
      2.07  (2015-09-13) fix compiler warnings
                         partial animated GIF support
                         limited 16-bpc PSD support
                         #ifdef unused functions
                         bug with < 92 byte PIC,PNM,HDR,TGA
      2.06  (2015-04-19) fix bug where PSD returns wrong '*comp' value
      2.05  (2015-04-19) fix bug in progressive JPEG handling, fix warning
      2.04  (2015-04-15) try to re-enable SIMD on MinGW 64-bit
      2.03  (2015-04-12) extra corruption checking (mmozeiko)
                         stbi_set_flip_vertically_on_load (nguillemot)
                         fix NEON support; fix mingw support
      2.02  (2015-01-19) fix incorrect assert, fix warning
      2.01  (2015-01-17) fix various warnings; suppress SIMD on gcc 32-bit without -msse2
      2.00b (2014-12-25) fix STBI_MALLOC in progressive JPEG
      2.00  (2014-12-25) optimize JPG, including x86 SSE2 & NEON SIMD (ryg)
                         progressive JPEG (stb)
                         PGM/PPM support (Ken Miller)
                         STBI_MALLOC,STBI_REALLOC,STBI_FREE
                         GIF bugfix -- seemingly never worked
                         STBI_NO_*, STBI_ONLY_*
      1.48  (2014-12-14) fix incorrectly-named assert()
      1.47  (2014-12-14) 1/2/4-bit PNG support, both direct and paletted (Omar Cornut & stb)
                         optimize PNG (ryg)
                         fix bug in interlaced PNG with user-specified channel count (stb)
      1.46  (2014-08-26)
              fix broken tRNS chunk (colorkey-style transparency) in non-paletted PNG
      1.45  (2014-08-16)
              fix MSVC-ARM internal compiler error by wrapping malloc
      1.44  (2014-08-07)
              various warning fixes from Ronny Chevalier
      1.43  (2014-07-15)
              fix MSVC-only compiler problem in code changed in 1.42
      1.42  (2014-07-09)
              don't define _CRT_SECURE_NO_WARNINGS (affects user code)
              fixes to stbi__cleanup_jpeg path
              added STBI_ASSERT to avoid requiring assert.h
      1.41  (2014-06-25)
              fix search&replace from 1.36 that messed up comments/error messages
      1.40  (2014-06-22)
              fix gcc struct-initialization warning
      1.39  (2014-06-15)
              fix to TGA optimization when req_comp != number of components in TGA;
              fix to GIF loading because BMP wasn't rewinding (whoops, no GIFs in my test suite)
              add support for BMP version 5 (more ignored fields)
      1.38  (2014-06-06)
              suppress MSVC warnings on integer casts truncating values
              fix accidental rename of 'skip' field of I/O
      1.37  (2014-06-04)
              remove duplicate typedef
      1.36  (2014-06-03)
              convert to header file single-file library
              if de-iphone isn't set, load iphone images color-swapped instead of returning NULL
      1.35  (2014-05-27)
              various warnings
              fix broken STBI_SIMD path
              fix bug where stbi_load_from_file no longer left file pointer in correct place
              fix broken non-easy path for 32-bit BMP (possibly never used)
              TGA optimization by Arseny Kapoulkine
      1.34  (unknown)
              use STBI_NOTUSED in stbi__resample_row_generic(), fix one more leak in tga failure case
      1.33  (2011-07-14)
              make stbi_is_hdr work in STBI_NO_HDR (as specified), minor compiler-friendly improvements
      1.32  (2011-07-13)
              support for "info" function for all supported filetypes (SpartanJ)
      1.31  (2011-06-20)
              a few more leak fixes, bug in PNG handling (SpartanJ)
      1.30  (2011-06-11)
              added ability to load files via callbacks to accomidate custom input streams (Ben Wenger)
              removed deprecated format-specific test/load functions
              removed support for installable file formats (stbi_loader) -- would have been broken for IO callbacks anyway
              error cases in bmp and tga give messages and don't leak (Raymond Barbiero, grisha)
              fix inefficiency in decoding 32-bit BMP (David Woo)
      1.29  (2010-08-16)
              various warning fixes from Aurelien Pocheville
      1.28  (2010-08-01)
              fix bug in GIF palette transparency (SpartanJ)
      1.27  (2010-08-01)
              cast-to-stbi_uc to fix warnings
      1.26  (2010-07-24)
              fix bug in file buffering for PNG reported by SpartanJ
      1.25  (2010-07-17)
              refix trans_data warning (Won Chun)
      1.24  (2010-07-12)
              perf improvements reading from files on platforms with lock-heavy fgetc()
              minor perf improvements for jpeg
              deprecated type-specific functions so we'll get feedback if they're needed
              attempt to fix trans_data warning (Won Chun)
      1.23    fixed bug in iPhone support
      1.22  (2010-07-10)
              removed image *writing* support
              stbi_info support from Jetro Lauha
              GIF support from Jean-Marc Lienher
              iPhone PNG-extensions from James Brown
              warning-fixes from Nicolas Schulz and Janez Zemva (i.stbi__err. Janez (U+017D)emva)
      1.21    fix use of 'stbi_uc' in header (reported by jon blow)
      1.20    added support for Softimage PIC, by Tom Seddon
      1.19    bug in interlaced PNG corruption check (found by ryg)
      1.18  (2008-08-02)
              fix a threading bug (local mutable static)
      1.17    support interlaced PNG
      1.16    major bugfix - stbi__convert_format converted one too many pixels
      1.15    initialize some fields for thread safety
      1.14    fix threadsafe conversion bug
              header-file-only version (#define STBI_HEADER_FILE_ONLY before including)
      1.13    threadsafe
      1.12    const qualifiers in the API
      1.11    Support installable IDCT, colorspace conversion routines
      1.10    Fixes for 64-bit (don't use "unsigned long")
              optimized upsampling by Fabian "ryg" Giesen
      1.09    Fix format-conversion for PSD code (bad global variables!)
      1.08    Thatcher Ulrich's PSD code integrated by Nicolas Schulz
      1.07    attempt to fix C++ warning/errors again
      1.06    attempt to fix C++ warning/errors again
      1.05    fix TGA loading to return correct *comp and use good luminance calc
      1.04    default float alpha is 1, not 255; use 'void *' for stbi_image_free
      1.03    bugfixes to STBI_NO_STDIO, STBI_NO_HDR
      1.02    support for (subset of) HDR files, float interface for preferred access to them
      1.01    fix bug: possible bug in handling right-side up bmps... not sure
              fix bug: the stbi__bmp_load() and stbi__tga_load() functions didn't work at all
      1.00    interface to zlib that skips zlib header
      0.99    correct handling of alpha in palette
      0.98    TGA loader by lonesock; dynamically add loaders (untested)
      0.97    jpeg errors on too large a file; also catch another malloc failure
      0.96    fix detection of invalid v value - particleman@mollyrocket forum
      0.95    during header scan, seek to markers in case of padding
      0.94    STBI_NO_STDIO to disable stdio usage; rename all #defines the same
      0.93    handle jpegtran output; verbose errors
      0.92    read 4,8,16,24,32-bit BMP files of several formats
      0.91    output 24-bit Windows 3.0 BMP files
      0.90    fix a few more warnings; bump version number to approach 1.0
      0.61    bugfixes due to Marc LeBlanc, Christopher Lloyd
      0.60    fix compiling as c++
      0.59    fix warnings: merge Dave Moore's -Wall fixes
      0.58    fix bug: zlib uncompressed mode len/nlen was wrong endian
      0.57    fix bug: jpg last huffman symbol before marker was >9 bits but less than 16 available
      0.56    fix bug: zlib uncompressed mode len vs. nlen
      0.55    fix bug: restart_interval not initialized to 0
      0.54    allow NULL for 'int *comp'
      0.53    fix bug in png 3->4; speedup png decoding
      0.52    png handles req_comp=3,4 directly; minor cleanup; jpeg comments
      0.51    obey req_comp requests, 1-component jpegs return as 1-component,
              on 'test' only check type, not whether we support this variant
      0.50  (2006-11-19)
              first released version
*/


/*
------------------------------------------------------------------------------
This software is available under 2 licenses -- choose whichever you prefer.
------------------------------------------------------------------------------
ALTERNATIVE A - MIT License
Copyright (c) 2017 Sean Barrett
Permission is hereby granted, free of charge, to any person obtaining a copy of
this software and associated documentation files (the "Software"), to deal in
the Software without restriction, including without limitation the rights to
use, copy, modify, merge, publish, distribute, sublicense, and/or sell copies
of the Software, and to permit persons to whom the Software is furnished to do
so, subject to the following conditions:
The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.
THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
------------------------------------------------------------------------------
ALTERNATIVE B - Public Domain (www.unlicense.org)
This is free and unencumbered software released into the public domain.
Anyone is free to copy, modify, publish, use, compile, sell, or distribute this
software, either in source code form or as a compiled binary, for any purpose,
commercial or non-commercial, and by any means.
In jurisdictions that recognize copyright laws, the author or authors of this
software dedicate any and all copyright interest in the software to the public
domain. We make this dedication for the benefit of the public at large and to
the detriment of our heirs and successors. We intend this dedication to be an
overt act of relinquishment in perpetuity of all present and future rights to
this software under copyright law.
THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN
ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION
WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
------------------------------------------------------------------------------
*/

/* ---- embedded public-domain 8x8 HUD font ---- */
/**
 * 8x8 monochrome bitmap fonts for rendering
 * Author: Daniel Hepper <daniel@hepper.net>
 *
 * License: Public Domain
 *
 * Based on:
 * // Summary: font8x8.h
 * // 8x8 monochrome bitmap fonts for rendering
 * //
 * // Author:
 * //     Marcel Sondaar
 * //     International Business Machines (public domain VGA fonts)
 * //
 * // License:
 * //     Public Domain
 *
 * Fetched from: http://dimensionalrift.homelinux.net/combuster/mos3/?p=viewsource&file=/modules/gfx/font8_8.asm
 **/

// Constant: font8x8_basic
// Contains an 8x8 font map for unicode points U+0000 - U+007F (basic latin)
static const unsigned char font8x8_basic[128][8] = {
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0000 (nul)
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0001
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0002
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0003
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0004
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0005
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0006
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0007
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0008
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0009
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+000A
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+000B
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+000C
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+000D
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+000E
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+000F
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0010
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0011
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0012
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0013
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0014
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0015
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0016
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0017
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0018
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0019
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+001A
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+001B
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+001C
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+001D
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+001E
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+001F
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0020 (space)
    { 0x18, 0x3C, 0x3C, 0x18, 0x18, 0x00, 0x18, 0x00},   // U+0021 (!)
    { 0x36, 0x36, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0022 (")
    { 0x36, 0x36, 0x7F, 0x36, 0x7F, 0x36, 0x36, 0x00},   // U+0023 (#)
    { 0x0C, 0x3E, 0x03, 0x1E, 0x30, 0x1F, 0x0C, 0x00},   // U+0024 ($)
    { 0x00, 0x63, 0x33, 0x18, 0x0C, 0x66, 0x63, 0x00},   // U+0025 (%)
    { 0x1C, 0x36, 0x1C, 0x6E, 0x3B, 0x33, 0x6E, 0x00},   // U+0026 (&)
    { 0x06, 0x06, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0027 (')
    { 0x18, 0x0C, 0x06, 0x06, 0x06, 0x0C, 0x18, 0x00},   // U+0028 (()
    { 0x06, 0x0C, 0x18, 0x18, 0x18, 0x0C, 0x06, 0x00},   // U+0029 ())
    { 0x00, 0x66, 0x3C, 0xFF, 0x3C, 0x66, 0x00, 0x00},   // U+002A (*)
    { 0x00, 0x0C, 0x0C, 0x3F, 0x0C, 0x0C, 0x00, 0x00},   // U+002B (+)
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C, 0x06},   // U+002C (,)
    { 0x00, 0x00, 0x00, 0x3F, 0x00, 0x00, 0x00, 0x00},   // U+002D (-)
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C, 0x00},   // U+002E (.)
    { 0x60, 0x30, 0x18, 0x0C, 0x06, 0x03, 0x01, 0x00},   // U+002F (/)
    { 0x3E, 0x63, 0x73, 0x7B, 0x6F, 0x67, 0x3E, 0x00},   // U+0030 (0)
    { 0x0C, 0x0E, 0x0C, 0x0C, 0x0C, 0x0C, 0x3F, 0x00},   // U+0031 (1)
    { 0x1E, 0x33, 0x30, 0x1C, 0x06, 0x33, 0x3F, 0x00},   // U+0032 (2)
    { 0x1E, 0x33, 0x30, 0x1C, 0x30, 0x33, 0x1E, 0x00},   // U+0033 (3)
    { 0x38, 0x3C, 0x36, 0x33, 0x7F, 0x30, 0x78, 0x00},   // U+0034 (4)
    { 0x3F, 0x03, 0x1F, 0x30, 0x30, 0x33, 0x1E, 0x00},   // U+0035 (5)
    { 0x1C, 0x06, 0x03, 0x1F, 0x33, 0x33, 0x1E, 0x00},   // U+0036 (6)
    { 0x3F, 0x33, 0x30, 0x18, 0x0C, 0x0C, 0x0C, 0x00},   // U+0037 (7)
    { 0x1E, 0x33, 0x33, 0x1E, 0x33, 0x33, 0x1E, 0x00},   // U+0038 (8)
    { 0x1E, 0x33, 0x33, 0x3E, 0x30, 0x18, 0x0E, 0x00},   // U+0039 (9)
    { 0x00, 0x0C, 0x0C, 0x00, 0x00, 0x0C, 0x0C, 0x00},   // U+003A (:)
    { 0x00, 0x0C, 0x0C, 0x00, 0x00, 0x0C, 0x0C, 0x06},   // U+003B (;)
    { 0x18, 0x0C, 0x06, 0x03, 0x06, 0x0C, 0x18, 0x00},   // U+003C (<)
    { 0x00, 0x00, 0x3F, 0x00, 0x00, 0x3F, 0x00, 0x00},   // U+003D (=)
    { 0x06, 0x0C, 0x18, 0x30, 0x18, 0x0C, 0x06, 0x00},   // U+003E (>)
    { 0x1E, 0x33, 0x30, 0x18, 0x0C, 0x00, 0x0C, 0x00},   // U+003F (?)
    { 0x3E, 0x63, 0x7B, 0x7B, 0x7B, 0x03, 0x1E, 0x00},   // U+0040 (@)
    { 0x0C, 0x1E, 0x33, 0x33, 0x3F, 0x33, 0x33, 0x00},   // U+0041 (A)
    { 0x3F, 0x66, 0x66, 0x3E, 0x66, 0x66, 0x3F, 0x00},   // U+0042 (B)
    { 0x3C, 0x66, 0x03, 0x03, 0x03, 0x66, 0x3C, 0x00},   // U+0043 (C)
    { 0x1F, 0x36, 0x66, 0x66, 0x66, 0x36, 0x1F, 0x00},   // U+0044 (D)
    { 0x7F, 0x46, 0x16, 0x1E, 0x16, 0x46, 0x7F, 0x00},   // U+0045 (E)
    { 0x7F, 0x46, 0x16, 0x1E, 0x16, 0x06, 0x0F, 0x00},   // U+0046 (F)
    { 0x3C, 0x66, 0x03, 0x03, 0x73, 0x66, 0x7C, 0x00},   // U+0047 (G)
    { 0x33, 0x33, 0x33, 0x3F, 0x33, 0x33, 0x33, 0x00},   // U+0048 (H)
    { 0x1E, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x1E, 0x00},   // U+0049 (I)
    { 0x78, 0x30, 0x30, 0x30, 0x33, 0x33, 0x1E, 0x00},   // U+004A (J)
    { 0x67, 0x66, 0x36, 0x1E, 0x36, 0x66, 0x67, 0x00},   // U+004B (K)
    { 0x0F, 0x06, 0x06, 0x06, 0x46, 0x66, 0x7F, 0x00},   // U+004C (L)
    { 0x63, 0x77, 0x7F, 0x7F, 0x6B, 0x63, 0x63, 0x00},   // U+004D (M)
    { 0x63, 0x67, 0x6F, 0x7B, 0x73, 0x63, 0x63, 0x00},   // U+004E (N)
    { 0x1C, 0x36, 0x63, 0x63, 0x63, 0x36, 0x1C, 0x00},   // U+004F (O)
    { 0x3F, 0x66, 0x66, 0x3E, 0x06, 0x06, 0x0F, 0x00},   // U+0050 (P)
    { 0x1E, 0x33, 0x33, 0x33, 0x3B, 0x1E, 0x38, 0x00},   // U+0051 (Q)
    { 0x3F, 0x66, 0x66, 0x3E, 0x36, 0x66, 0x67, 0x00},   // U+0052 (R)
    { 0x1E, 0x33, 0x07, 0x0E, 0x38, 0x33, 0x1E, 0x00},   // U+0053 (S)
    { 0x3F, 0x2D, 0x0C, 0x0C, 0x0C, 0x0C, 0x1E, 0x00},   // U+0054 (T)
    { 0x33, 0x33, 0x33, 0x33, 0x33, 0x33, 0x3F, 0x00},   // U+0055 (U)
    { 0x33, 0x33, 0x33, 0x33, 0x33, 0x1E, 0x0C, 0x00},   // U+0056 (V)
    { 0x63, 0x63, 0x63, 0x6B, 0x7F, 0x77, 0x63, 0x00},   // U+0057 (W)
    { 0x63, 0x63, 0x36, 0x1C, 0x1C, 0x36, 0x63, 0x00},   // U+0058 (X)
    { 0x33, 0x33, 0x33, 0x1E, 0x0C, 0x0C, 0x1E, 0x00},   // U+0059 (Y)
    { 0x7F, 0x63, 0x31, 0x18, 0x4C, 0x66, 0x7F, 0x00},   // U+005A (Z)
    { 0x1E, 0x06, 0x06, 0x06, 0x06, 0x06, 0x1E, 0x00},   // U+005B ([)
    { 0x03, 0x06, 0x0C, 0x18, 0x30, 0x60, 0x40, 0x00},   // U+005C (\)
    { 0x1E, 0x18, 0x18, 0x18, 0x18, 0x18, 0x1E, 0x00},   // U+005D (])
    { 0x08, 0x1C, 0x36, 0x63, 0x00, 0x00, 0x00, 0x00},   // U+005E (^)
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF},   // U+005F (_)
    { 0x0C, 0x0C, 0x18, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+0060 (`)
    { 0x00, 0x00, 0x1E, 0x30, 0x3E, 0x33, 0x6E, 0x00},   // U+0061 (a)
    { 0x07, 0x06, 0x06, 0x3E, 0x66, 0x66, 0x3B, 0x00},   // U+0062 (b)
    { 0x00, 0x00, 0x1E, 0x33, 0x03, 0x33, 0x1E, 0x00},   // U+0063 (c)
    { 0x38, 0x30, 0x30, 0x3e, 0x33, 0x33, 0x6E, 0x00},   // U+0064 (d)
    { 0x00, 0x00, 0x1E, 0x33, 0x3f, 0x03, 0x1E, 0x00},   // U+0065 (e)
    { 0x1C, 0x36, 0x06, 0x0f, 0x06, 0x06, 0x0F, 0x00},   // U+0066 (f)
    { 0x00, 0x00, 0x6E, 0x33, 0x33, 0x3E, 0x30, 0x1F},   // U+0067 (g)
    { 0x07, 0x06, 0x36, 0x6E, 0x66, 0x66, 0x67, 0x00},   // U+0068 (h)
    { 0x0C, 0x00, 0x0E, 0x0C, 0x0C, 0x0C, 0x1E, 0x00},   // U+0069 (i)
    { 0x30, 0x00, 0x30, 0x30, 0x30, 0x33, 0x33, 0x1E},   // U+006A (j)
    { 0x07, 0x06, 0x66, 0x36, 0x1E, 0x36, 0x67, 0x00},   // U+006B (k)
    { 0x0E, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x1E, 0x00},   // U+006C (l)
    { 0x00, 0x00, 0x33, 0x7F, 0x7F, 0x6B, 0x63, 0x00},   // U+006D (m)
    { 0x00, 0x00, 0x1F, 0x33, 0x33, 0x33, 0x33, 0x00},   // U+006E (n)
    { 0x00, 0x00, 0x1E, 0x33, 0x33, 0x33, 0x1E, 0x00},   // U+006F (o)
    { 0x00, 0x00, 0x3B, 0x66, 0x66, 0x3E, 0x06, 0x0F},   // U+0070 (p)
    { 0x00, 0x00, 0x6E, 0x33, 0x33, 0x3E, 0x30, 0x78},   // U+0071 (q)
    { 0x00, 0x00, 0x3B, 0x6E, 0x66, 0x06, 0x0F, 0x00},   // U+0072 (r)
    { 0x00, 0x00, 0x3E, 0x03, 0x1E, 0x30, 0x1F, 0x00},   // U+0073 (s)
    { 0x08, 0x0C, 0x3E, 0x0C, 0x0C, 0x2C, 0x18, 0x00},   // U+0074 (t)
    { 0x00, 0x00, 0x33, 0x33, 0x33, 0x33, 0x6E, 0x00},   // U+0075 (u)
    { 0x00, 0x00, 0x33, 0x33, 0x33, 0x1E, 0x0C, 0x00},   // U+0076 (v)
    { 0x00, 0x00, 0x63, 0x6B, 0x7F, 0x7F, 0x36, 0x00},   // U+0077 (w)
    { 0x00, 0x00, 0x63, 0x36, 0x1C, 0x36, 0x63, 0x00},   // U+0078 (x)
    { 0x00, 0x00, 0x33, 0x33, 0x33, 0x3E, 0x30, 0x1F},   // U+0079 (y)
    { 0x00, 0x00, 0x3F, 0x19, 0x0C, 0x26, 0x3F, 0x00},   // U+007A (z)
    { 0x38, 0x0C, 0x0C, 0x07, 0x0C, 0x0C, 0x38, 0x00},   // U+007B ({)
    { 0x18, 0x18, 0x18, 0x00, 0x18, 0x18, 0x18, 0x00},   // U+007C (|)
    { 0x07, 0x0C, 0x0C, 0x38, 0x0C, 0x0C, 0x07, 0x00},   // U+007D (})
    { 0x6E, 0x3B, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},   // U+007E (~)
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}    // U+007F
};

typedef struct jval jval;

/* ==========================================================================
 * 1. small utilities
 * ========================================================================== */
static void die(const char *fmt, ...) {
    va_list ap; va_start(ap, fmt);
    fprintf(stderr, "vrmv4l: "); vfprintf(stderr, fmt, ap); fprintf(stderr, "\n");
    va_end(ap); exit(1);
}
static void msg(const char *fmt, ...) {
    va_list ap; va_start(ap, fmt);
    vfprintf(stderr, fmt, ap); fprintf(stderr, "\n");
    va_end(ap);
}
static void *xmalloc(size_t n) { void *p = malloc(n ? n : 1); if (!p) die("out of memory"); return p; }
static void *xcalloc(size_t n, size_t s) { void *p = calloc(n ? n : 1, s ? s : 1); if (!p) die("out of memory"); return p; }
static void *xrealloc(void *p, size_t n) { void *q = realloc(p, n ? n : 1); if (!q) die("out of memory"); return q; }
static char *xstrdup(const char *s) {
    size_t n = strlen(s) + 1; char *p = xmalloc(n); memcpy(p, s, n); return p;
}
static double now_sec(void) {
    struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + ts.tv_nsec * 1e-9;
}
static float clampf(float v, float a, float b) { return v < a ? a : (v > b ? b : v); }
static float lerpf(float a, float b, float t) { return a + (b - a) * t; }
#define PI_F 3.14159265358979323846f

/* simple growable array */
#define VEC(T) struct { T *data; int n, cap; }
#define vec_push(a, v) do { \
    if ((a)->n >= (a)->cap) { \
        (a)->cap = (a)->cap ? (a)->cap * 2 : 8; \
        (a)->data = xrealloc((a)->data, sizeof(*(a)->data) * (size_t)(a)->cap); \
    } \
    (a)->data[(a)->n++] = (v); \
} while (0)
#define vec_free(a) do { free((a)->data); (a)->data = 0; (a)->n = (a)->cap = 0; } while (0)

/* ==========================================================================
 * 2. vector / quaternion / matrix math
 * ========================================================================== */
typedef struct { float x, y, z; } vec3;
typedef struct { float x, y, z, w; } quat;
typedef struct { float m[16]; } mat4;

static vec3 v3(float x, float y, float z) { vec3 r; r.x = x; r.y = y; r.z = z; return r; }
static vec3 v3add(vec3 a, vec3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static vec3 v3sub(vec3 a, vec3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static vec3 v3scale(vec3 a, float s) { return v3(a.x * s, a.y * s, a.z * s); }
static float v3dot(vec3 a, vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static vec3 v3cross(vec3 a, vec3 b) {
    return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static float v3len(vec3 a) { return sqrtf(v3dot(a, a)); }
static vec3 v3norm(vec3 a) { float l = v3len(a); return l > 1e-12f ? v3scale(a, 1.0f / l) : v3(0, 0, 0); }

static quat quat_id(void) { quat q; q.x = q.y = q.z = 0; q.w = 1; return q; }
static quat quat_mul(quat a, quat b) { /* a * b */
    quat r;
    r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    return r;
}
static quat quat_norm(quat q) {
    float l = sqrtf(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (l < 1e-12f) return quat_id();
    q.x /= l; q.y /= l; q.z /= l; q.w /= l; return q;
}
static quat quat_axis_angle(vec3 axis, float ang) {
    vec3 a = v3norm(axis); float h = ang * 0.5f, s = sinf(h);
    quat q; q.x = a.x * s; q.y = a.y * s; q.z = a.z * s; q.w = cosf(h); return q;
}
static quat quat_slerp(quat a, quat b, float t) {
    float d = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    if (d < 0.0f) { b.x = -b.x; b.y = -b.y; b.z = -b.z; b.w = -b.w; d = -d; }
    if (d > 0.9995f) {
        quat r; r.x = lerpf(a.x, b.x, t); r.y = lerpf(a.y, b.y, t);
        r.z = lerpf(a.z, b.z, t); r.w = lerpf(a.w, b.w, t);
        return quat_norm(r);
    }
    float th = acosf(clampf(d, -1.0f, 1.0f));
    float s = sinf(th), s0 = sinf((1.0f - t) * th) / s, s1 = sinf(t * th) / s;
    quat r;
    r.x = a.x * s0 + b.x * s1; r.y = a.y * s0 + b.y * s1;
    r.z = a.z * s0 + b.z * s1; r.w = a.w * s0 + b.w * s1;
    return r;
}
static quat quat_from_mat3(const float m[9]) { /* column-major 3x3 rotation */
    quat q; float tr = m[0] + m[4] + m[8];
    if (tr > 0) {
        float s = sqrtf(tr + 1.0f) * 2.0f;
        q.w = 0.25f * s; q.x = (m[7] - m[5]) / s; q.y = (m[2] - m[6]) / s; q.z = (m[3] - m[1]) / s;
    } else if (m[0] > m[4] && m[0] > m[8]) {
        float s = sqrtf(1.0f + m[0] - m[4] - m[8]) * 2.0f;
        q.w = (m[7] - m[5]) / s; q.x = 0.25f * s; q.y = (m[1] + m[3]) / s; q.z = (m[2] + m[6]) / s;
    } else if (m[4] > m[8]) {
        float s = sqrtf(1.0f + m[4] - m[0] - m[8]) * 2.0f;
        q.w = (m[2] - m[6]) / s; q.x = (m[1] + m[3]) / s; q.y = 0.25f * s; q.z = (m[5] + m[7]) / s;
    } else {
        float s = sqrtf(1.0f + m[8] - m[0] - m[4]) * 2.0f;
        q.w = (m[3] - m[1]) / s; q.x = (m[2] + m[6]) / s; q.y = (m[5] + m[7]) / s; q.z = 0.25f * s;
    }
    return quat_norm(q);
}
static void quat_to_mat3(quat q, float m[9]) { /* column-major */
    float x = q.x, y = q.y, z = q.z, w = q.w;
    m[0] = 1 - 2 * (y * y + z * z); m[1] = 2 * (x * y + z * w);     m[2] = 2 * (x * z - y * w);
    m[3] = 2 * (x * y - z * w);     m[4] = 1 - 2 * (x * x + z * z); m[5] = 2 * (y * z + x * w);
    m[6] = 2 * (x * z + y * w);     m[7] = 2 * (y * z - x * w);     m[8] = 1 - 2 * (x * x + y * y);
}

static void mat4_ident(mat4 *o) { memset(o->m, 0, sizeof(o->m)); o->m[0] = o->m[5] = o->m[10] = o->m[15] = 1.0f; }
static mat4 mat4_mul(mat4 a, mat4 b) { /* a * b, column major */
    mat4 r; int i, j, k;
    for (j = 0; j < 4; j++)
        for (i = 0; i < 4; i++) {
            float s = 0; for (k = 0; k < 4; k++) s += a.m[k * 4 + i] * b.m[j * 4 + k];
            r.m[j * 4 + i] = s;
        }
    return r;
}
static mat4 mat4_trs(vec3 t, quat r, vec3 s) {
    float rm[9]; quat_to_mat3(r, rm); mat4 o;
    o.m[0] = rm[0] * s.x; o.m[1] = rm[1] * s.x; o.m[2] = rm[2] * s.x; o.m[3] = 0;
    o.m[4] = rm[3] * s.y; o.m[5] = rm[4] * s.y; o.m[6] = rm[5] * s.y; o.m[7] = 0;
    o.m[8] = rm[6] * s.z; o.m[9] = rm[7] * s.z; o.m[10] = rm[8] * s.z; o.m[11] = 0;
    o.m[12] = t.x; o.m[13] = t.y; o.m[14] = t.z; o.m[15] = 1;
    return o;
}
static mat4 mat4_perspective(float fovy, float aspect, float zn, float zf) {
    mat4 o; memset(o.m, 0, sizeof(o.m));
    float f = 1.0f / tanf(fovy * 0.5f);
    o.m[0] = f / aspect; o.m[5] = f;
    o.m[10] = (zf + zn) / (zn - zf); o.m[11] = -1.0f;
    o.m[14] = 2.0f * zf * zn / (zn - zf);
    return o;
}
static mat4 mat4_ortho(float l, float r, float b, float t, float n, float f) {
    mat4 o; memset(o.m, 0, sizeof(o.m));
    o.m[0] = 2 / (r - l); o.m[5] = 2 / (t - b); o.m[10] = -2 / (f - n);
    o.m[12] = -(r + l) / (r - l); o.m[13] = -(t + b) / (t - b); o.m[14] = -(f + n) / (f - n);
    o.m[15] = 1; return o;
}
static mat4 mat4_look_at(vec3 eye, vec3 at, vec3 up) {
    vec3 f = v3norm(v3sub(at, eye));
    vec3 s = v3norm(v3cross(f, up));
    vec3 u = v3cross(s, f);
    mat4 o;
    o.m[0] = s.x; o.m[4] = s.y; o.m[8] = s.z; o.m[12] = -v3dot(s, eye);
    o.m[1] = u.x; o.m[5] = u.y; o.m[9] = u.z; o.m[13] = -v3dot(u, eye);
    o.m[2] = -f.x; o.m[6] = -f.y; o.m[10] = -f.z; o.m[14] = v3dot(f, eye);
    o.m[3] = 0; o.m[7] = 0; o.m[11] = 0; o.m[15] = 1;
    return o;
}

/* ==========================================================================
 * 3. tiny JSON parser (DOM)
 * ========================================================================== */
enum { JNULL, JBOOL, JNUM, JSTR, JARR, JOBJ };
typedef struct jval jval;
struct jval {
    int type;
    double num;
    int bval;
    char *str;            /* for JSTR */
    jval **items; int n;  /* for JARR */
    char **keys; jval **vals; int nv; /* for JOBJ */
};
typedef struct { const char *s; size_t n, i; int err; } jparser;

static jval *jnew(int t) { jval *v = xcalloc(1, sizeof(jval)); v->type = t; return v; }
static void jskip(jparser *p) {
    while (p->i < p->n) {
        char c = p->s[p->i];
        if (c == 32 || c == 9 || c == 10 || c == 13) p->i++;
        else break;
    }
}
static jval *jparse_val(jparser *p, int depth);
static jval *jparse_str(jparser *p) {
    char *out; size_t oi = 0;
    if (p->i >= p->n || p->s[p->i] != 34) { p->err = 1; return jnew(JNULL); }
    p->i++;
    out = xmalloc(p->n - p->i + 1);
    while (p->i < p->n) {
        unsigned char c = (unsigned char)p->s[p->i];
        if (c == 34) break;
        if (c == 92 && p->i + 1 < p->n) {
            char e = p->s[p->i + 1]; p->i += 2;
            switch (e) {
            case 110: out[oi++] = 10; break;
            case 116: out[oi++] = 9; break;
            case 114: out[oi++] = 13; break;
            case 98: out[oi++] = 8; break;
            case 102: out[oi++] = 12; break;
            case 47: out[oi++] = 47; break;
            case 92: out[oi++] = 92; break;
            case 34: out[oi++] = 34; break;
            case 117: {
                unsigned cp = 0; int k;
                for (k = 0; k < 4 && p->i < p->n; k++) {
                    char h = p->s[p->i++]; cp <<= 4;
                    if (h >= 48 && h <= 57) cp |= (unsigned)(h - 48);
                    else if (h >= 97 && h <= 102) cp |= (unsigned)(h - 87);
                    else if (h >= 65 && h <= 70) cp |= (unsigned)(h - 55);
                }
                if (cp >= 0xD800 && cp <= 0xDBFF && p->i + 1 < p->n &&
                    p->s[p->i] == 92 && p->s[p->i + 1] == 117) {
                    unsigned lo = 0; p->i += 2;
                    for (k = 0; k < 4 && p->i < p->n; k++) {
                        char h = p->s[p->i++]; lo <<= 4;
                        if (h >= 48 && h <= 57) lo |= (unsigned)(h - 48);
                        else if (h >= 97 && h <= 102) lo |= (unsigned)(h - 87);
                        else if (h >= 65 && h <= 70) lo |= (unsigned)(h - 55);
                    }
                    cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
                }
                if (cp < 0x80) out[oi++] = (char)cp;
                else if (cp < 0x800) {
                    out[oi++] = (char)(0xC0 | (cp >> 6));
                    out[oi++] = (char)(0x80 | (cp & 0x3F));
                } else if (cp < 0x10000) {
                    out[oi++] = (char)(0xE0 | (cp >> 12));
                    out[oi++] = (char)(0x80 | ((cp >> 6) & 0x3F));
                    out[oi++] = (char)(0x80 | (cp & 0x3F));
                } else {
                    out[oi++] = (char)(0xF0 | (cp >> 18));
                    out[oi++] = (char)(0x80 | ((cp >> 12) & 0x3F));
                    out[oi++] = (char)(0x80 | ((cp >> 6) & 0x3F));
                    out[oi++] = (char)(0x80 | (cp & 0x3F));
                }
                break;
            }
            default: out[oi++] = e; break;
            }
            continue;
        }
        out[oi++] = (char)c; p->i++;
    }
    if (p->i < p->n && p->s[p->i] == 34) p->i++;
    out[oi] = 0;
    { jval *v = jnew(JSTR); v->str = out; return v; }
}
static jval *jparse_val(jparser *p, int depth) {
    char c;
    jskip(p);
    if (depth > 200 || p->i >= p->n) { p->err = 1; return jnew(JNULL); }
    c = p->s[p->i];
    if (c == 34) return jparse_str(p);
    if (c == 123) {
        jval *o = jnew(JOBJ); int cap = 0; p->i++;
        for (;;) {
            jval *k, *v;
            jskip(p);
            if (p->i < p->n && p->s[p->i] == 125) { p->i++; break; }
            k = jparse_str(p);
            jskip(p);
            if (p->i >= p->n || p->s[p->i] != 58) { p->err = 1; break; }
            p->i++;
            v = jparse_val(p, depth + 1);
            if (o->nv >= cap) {
                cap = cap ? cap * 2 : 8;
                o->keys = xrealloc(o->keys, sizeof(char *) * (size_t)cap);
                o->vals = xrealloc(o->vals, sizeof(jval *) * (size_t)cap);
            }
            o->keys[o->nv] = k->str; o->vals[o->nv] = v; o->nv++;
            jskip(p);
            if (p->i < p->n && p->s[p->i] == 44) { p->i++; continue; }
            if (p->i < p->n && p->s[p->i] == 125) { p->i++; break; }
            p->err = 1; break;
        }
        return o;
    }
    if (c == 91) {
        jval *a = jnew(JARR); int cap = 0; p->i++;
        for (;;) {
            jval *v;
            jskip(p);
            if (p->i < p->n && p->s[p->i] == 93) { p->i++; break; }
            v = jparse_val(p, depth + 1);
            if (a->n >= cap) {
                cap = cap ? cap * 2 : 8;
                a->items = xrealloc(a->items, sizeof(jval *) * (size_t)cap);
            }
            a->items[a->n++] = v;
            jskip(p);
            if (p->i < p->n && p->s[p->i] == 44) { p->i++; continue; }
            if (p->i < p->n && p->s[p->i] == 93) { p->i++; break; }
            p->err = 1; break;
        }
        return a;
    }
    if (c == 116) { p->i += 4; { jval *v = jnew(JBOOL); v->bval = 1; return v; } }
    if (c == 102) { p->i += 5; { jval *v = jnew(JBOOL); v->bval = 0; return v; } }
    if (c == 110) { p->i += 4; return jnew(JNULL); }
    {
        char *endp = 0; double d = strtod(p->s + p->i, &endp);
        jval *v = jnew(JNUM); v->num = d;
        if (endp == p->s + p->i) p->err = 1; else p->i = (size_t)(endp - p->s);
        return v;
    }
}
static jval *json_parse(const char *s, size_t n) {
    jparser p; jval *v;
    p.s = s; p.n = n; p.i = 0; p.err = 0;
    v = jparse_val(&p, 0);
    if (p.err) msg("warning: json parse error near byte %zu", p.i);
    return v;
}
static jval *jget(jval *o, const char *key) {
    int i;
    if (!o || o->type != JOBJ) return 0;
    for (i = 0; i < o->nv; i++) if (strcmp(o->keys[i], key) == 0) return o->vals[i];
    return 0;
}
static jval *jidx(jval *a, int i) {
    if (!a || a->type != JARR || i < 0 || i >= a->n) return 0;
    return a->items[i];
}
static int jlen(jval *a) { return (a && a->type == JARR) ? a->n : 0; }
static double jnum(jval *v, double dflt) { return (v && v->type == JNUM) ? v->num : dflt; }
static int jint(jval *v, int dflt) { return (v && v->type == JNUM) ? (int)(v->num + (v->num < 0 ? -0.5 : 0.5)) : dflt; }
static const char *jstr(jval *v, const char *dflt) { return (v && v->type == JSTR) ? v->str : dflt; }
static double jnum_at(jval *arr, int i, double dflt) { return jnum(jidx(arr, i), dflt); }
static int jint_at(jval *arr, int i, int dflt) { return jint(jidx(arr, i), dflt); }
static vec3 jvec3(jval *a, vec3 dflt) {
    if (!a || a->type != JARR || a->n < 3) return dflt;
    return v3((float)jnum_at(a, 0, dflt.x), (float)jnum_at(a, 1, dflt.y), (float)jnum_at(a, 2, dflt.z));
}

/* ==========================================================================
 * 4. file helpers and image decoding (PNG via libpng, JPEG via libjpeg)
 * ========================================================================== */
static unsigned char *read_file(const char *path, size_t *out_len) {
    FILE *f = fopen(path, "rb");
    unsigned char *buf; long sz;
    if (!f) return 0;
    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return 0; }
    sz = ftell(f); if (sz < 0) { fclose(f); return 0; }
    rewind(f);
    buf = xmalloc((size_t)sz + 1);
    if (sz > 0 && fread(buf, 1, (size_t)sz, f) != (size_t)sz) { fclose(f); free(buf); return 0; }
    fclose(f); buf[sz] = 0;
    *out_len = (size_t)sz;
    return buf;
}

static int b64val(int c) {
    if (c >= 65 && c <= 90) return c - 65;
    if (c >= 97 && c <= 122) return c - 97 + 26;
    if (c >= 48 && c <= 57) return c - 48 + 52;
    if (c == 43) return 62;
    if (c == 47) return 63;
    return -1;
}
static unsigned char *base64_decode(const char *s, size_t n, size_t *outlen) {
    unsigned char *out = xmalloc(n / 4 * 3 + 4);
    size_t oi = 0; unsigned acc = 0; int bits = 0; size_t i;
    for (i = 0; i < n; i++) {
        int c = (unsigned char)s[i], v;
        if (c == 61) break;
        v = b64val(c); if (v < 0) continue;
        acc = (acc << 6) | (unsigned)v; bits += 6;
        if (bits >= 8) { bits -= 8; out[oi++] = (unsigned char)((acc >> bits) & 0xFF); }
    }
    *outlen = oi;
    return out;
}

typedef struct {
    int w, h, comp;      /* decoded output is always 4-component RGBA */
    unsigned char *px;
} image_t;

static image_t *image_decode(const unsigned char *data, size_t len) {
    image_t *im;
    unsigned char *px;
    int w = 0, h = 0, source_comp = 0;
    if (!data || len == 0 || len > (size_t)INT_MAX) return 0;
    /* RGBA output covers both VRM textures and MJPEG frames; the camera
     * reader simply consumes the first three components. */
    px = stbi_load_from_memory(data, (int)len, &w, &h, &source_comp, 4);
    if (!px) return 0;
    im = xcalloc(1, sizeof(image_t));
    im->w = w; im->h = h; im->comp = 4; im->px = px;
    return im;
}

/* ==========================================================================
 * 5. glTF / VRM data structures
 * ========================================================================== */
typedef struct {
    float *f;        /* decoded values (floats) */
    unsigned int *u; /* decoded values (indices) */
    int count;       /* number of elements */
    int ncomp;       /* components per element */
    int ctype;
    int normalized;
} acc_t;

typedef struct { char *name; int scene_node; vec3 t; quat r; vec3 s; int mesh; int skin; int *children; int nchild;
                 float *weights; int nweights; } gnode_t;

typedef struct {
    int material, mode;
    int vcount, icount;
    int has_skin;
    int pos_acc;      /* POSITION accessor index, shared buffers are reused */
    int shared;       /* 1 if cpos/cnrm/tpos/tnrm are owned by another prim */
    unsigned int vao, vbo, ibo;
    /* per-vertex arrays in the vbo */
    float *pos;      /* base positions, vcount*3 */
    float *nrm;      /* base normals, vcount*3 */
    float *uv;       /* vcount*2 */
    unsigned char *joints; /* vcount*4 */
    float *weights;  /* vcount*4 */
    int ntarget;
    float *tpos;     /* ntarget*vcount*3 */
    float *tnrm;     /* ntarget*vcount*3 */
    unsigned int *idx;
    float *cpos;     /* current morphed positions */
    float *cnrm;
} prim_t;

typedef struct { char *name; prim_t *prims; int nprims; int *target_global; int ntarget_global; } mesh_t;

typedef struct {
    unsigned int tex;
    float base[4];
    int alpha_mode;  /* 0 opaque, 1 mask, 2 blend */
    float alpha_cutoff;
    int double_sided;
    float emissive[3];
    int has_base_tex;
    int unlit;
    int cull;
    int zwrite;
    int srcalpha, dstalpha;
} material_t;

typedef struct { unsigned int tex; int w, h; } texture_t;

typedef struct {
    int *joints; int njoints;
    mat4 *ibm;           /* inverse bind matrices */
    int *map_node_to_joint;
    mat4 *joint_mat;
    int root;
} skin_t;

enum { HB_HIPS = 0, HB_SPINE, HB_CHEST, HB_UPPERCHEST, HB_NECK, HB_HEAD, HB_LEFTSHOULDER,
       HB_RIGHTSHOULDER, HB_LEFTUPPERARM, HB_RIGHTUPPERARM, HB_LEFTLOWERARM, HB_RIGHTLOWERARM,
       HB_LEFTHAND, HB_RIGHTHAND, HB_LEFTUPPERLEG, HB_RIGHTUPPERLEG, HB_LEFTLOWERLEG,
       HB_RIGHTLOWERLEG, HB_LEFTFOOT, HB_RIGHTFOOT, HB_LEFTEYE, HB_RIGHTEYE, HB_LEFTTOES,
       HB_RIGHTTOES, HB_LEFTTHUMBPROXIMAL, HB_LEFTTHUMBINTERMEDIATE, HB_LEFTTHUMBDISTAL,
       HB_LEFTINDEXPROXIMAL, HB_LEFTINDEXINTERMEDIATE, HB_LEFTINDEXDISTAL,
       HB_LEFTMIDDLEPROXIMAL, HB_LEFTMIDDLEINTERMEDIATE, HB_LEFTMIDDLEDISTAL,
       HB_LEFTRINGPROXIMAL, HB_LEFTRINGINTERMEDIATE, HB_LEFTRINGDISTAL,
       HB_LEFTLITTLEPROXIMAL, HB_LEFTLITTLEINTERMEDIATE, HB_LEFTLITTLEDISTAL,
       HB_RIGHTTHUMBPROXIMAL, HB_RIGHTTHUMBINTERMEDIATE, HB_RIGHTTHUMBDISTAL,
       HB_RIGHTINDEXPROXIMAL, HB_RIGHTINDEXINTERMEDIATE, HB_RIGHTINDEXDISTAL,
       HB_RIGHTMIDDLEPROXIMAL, HB_RIGHTMIDDLEINTERMEDIATE, HB_RIGHTMIDDLEDISTAL,
       HB_RIGHTRINGPROXIMAL, HB_RIGHTRINGINTERMEDIATE, HB_RIGHTRINGDISTAL,
       HB_RIGHTLITTLEPROXIMAL, HB_RIGHTLITTLEINTERMEDIATE, HB_RIGHTLITTLEDISTAL,
       HB_LEFTHANDTHUMB, HB_COUNT };

static const char *hb_names[HB_COUNT] = {
    "hips", "spine", "chest", "upperChest", "neck", "head", "leftShoulder", "rightShoulder",
    "leftUpperArm", "rightUpperArm", "leftLowerArm", "rightLowerArm", "leftHand", "rightHand",
    "leftUpperLeg", "rightUpperLeg", "leftLowerLeg", "rightLowerLeg", "leftFoot", "rightFoot",
    "leftEye", "rightEye", "leftToes", "rightToes", "leftThumbProximal",
    "leftThumbIntermediate", "leftThumbDistal", "leftIndexProximal", "leftIndexIntermediate",
    "leftIndexDistal", "leftMiddleProximal", "leftMiddleIntermediate", "leftMiddleDistal",
    "leftRingProximal", "leftRingIntermediate", "leftRingDistal", "leftLittleProximal",
    "leftLittleIntermediate", "leftLittleDistal", "rightThumbProximal",
    "rightThumbIntermediate", "rightThumbDistal", "rightIndexProximal", "rightIndexIntermediate",
    "rightIndexDistal", "rightMiddleProximal", "rightMiddleIntermediate", "rightMiddleDistal",
    "rightRingProximal", "rightRingIntermediate", "rightRingDistal", "rightLittleProximal",
    "rightLittleIntermediate", "rightLittleDistal", "leftHandThumb"
};
/* VRM 0.x humanoid bone names (camelCase without the left/right prefix difference) */
static const char *hb_names0[HB_COUNT] = {
    "hips", "spine", "chest", "upperChest", "neck", "head", "leftShoulder", "rightShoulder",
    "leftUpperArm", "rightUpperArm", "leftLowerArm", "rightLowerArm", "leftHand", "rightHand",
    "leftUpperLeg", "rightUpperLeg", "leftLowerLeg", "rightLowerLeg", "leftFoot", "rightFoot",
    "leftEye", "rightEye", "leftToes", "rightToes", "leftThumbProximal",
    "leftThumbIntermediate", "leftThumbDistal", "leftIndexProximal", "leftIndexIntermediate",
    "leftIndexDistal", "leftMiddleProximal", "leftMiddleIntermediate", "leftMiddleDistal",
    "leftRingProximal", "leftRingIntermediate", "leftRingDistal", "leftLittleProximal",
    "leftLittleIntermediate", "leftLittleDistal", "rightThumbProximal",
    "rightThumbIntermediate", "rightThumbDistal", "rightIndexProximal", "rightIndexIntermediate",
    "rightIndexDistal", "rightMiddleProximal", "rightMiddleIntermediate", "rightMiddleDistal",
    "rightRingProximal", "rightRingIntermediate", "rightRingDistal", "rightLittleProximal",
    "rightLittleIntermediate", "rightLittleDistal", ""
};

/* expression slots */
enum { EX_NEUTRAL = 0, EX_HAPPY, EX_ANGRY, EX_SAD, EX_RELAXED, EX_BLINK, EX_BLINK_L, EX_BLINK_R,
       EX_AA, EX_IH, EX_OU, EX_EE, EX_OH, EX_LOOKUP, EX_LOOKDOWN, EX_LOOKLEFT, EX_LOOKRIGHT,
       EX_COUNT };
static const char *ex_names1[EX_COUNT] = { "neutral", "happy", "angry", "sad", "relaxed",
    "blink", "blinkLeft", "blinkRight", "aa", "ih", "ou", "ee", "oh",
    "lookUp", "lookDown", "lookLeft", "lookRight" };
static const char *ex_names0[EX_COUNT] = { "neutral", "joy", "angry", "sorrow", "fun",
    "blink", "blink_l", "blink_r", "a", "i", "u", "e", "o",
    "", "", "", "" };

typedef struct {
    int node;        /* node this bind applies to */
    int index;       /* morph target index on that node mesh */
    float weight;
} exbind_t;

typedef struct { exbind_t *binds; int nbinds; int is_binary; } expr_t;

typedef struct {
    int bone_node[HB_COUNT];
    expr_t expr[EX_COUNT];
    int is_vrm0;
    char *title; int version;
    int *spring_nodes; int nspring;
} vrm_t;

typedef struct {
    unsigned char *glb;
    size_t glb_len;
    char *path;
    unsigned char *filebuf;
    jval *json;
    int node_count; gnode_t *nodes;
    int mesh_count; mesh_t *meshes;
    int material_count; material_t *materials;
    int skin_count; skin_t *skins;
    int node_world_ready;
    mat4 *world;
    mat4 *local;
    int *parent;
    vrm_t vrm;
    int bounds_ready; vec3 bmin, bmax;
    int *morph_off; int morph_total; float *morph_w;
    float **node_mesh_w;
} gltf_t;

/* ==========================================================================
 * 6. glTF loading
 * ========================================================================== */
static unsigned char *gltf_fetch_buffer(gltf_t *g, int idx, size_t *len) {
    jval *bufs = jget(g->json, "buffers");
    jval *b = jidx(bufs, idx);
    const char *uri;
    *len = 0;
    if (!b) return 0;
    uri = jstr(jget(b, "uri"), 0);
    if (!uri) { /* GLB embedded buffer: whole BIN chunk */
        if (idx == 0 && g->glb) {
            *len = g->glb_len;
            return g->glb;
        }
        return 0;
    }
    if (strncmp(uri, "data:", 5) == 0) {
        const char *comma = strchr(uri, 44);
        if (!comma) return 0;
        return base64_decode(comma + 1, strlen(comma + 1), len);
    }
    { /* external file relative to the glb */
        char *path = xstrdup(g->path ? g->path : "");
        char *dir = dirname(path);
        char *full = xmalloc(strlen(dir) + strlen(uri) + 2);
        unsigned char *data;
        sprintf(full, "%s/%s", dir, uri);
        data = read_file(full, len);
        free(full); free(path);
        return data;
    }
}

static acc_t acc_decode(gltf_t *g, int idx) {
    acc_t a;
    jval *accs, *ac, *bv, *bvs;
    const char *type;
    int bvidx, acc_off, stride, compsize;
    unsigned char *base;
    size_t base_len = 0;
    int i, k;
    memset(&a, 0, sizeof(a));
    accs = jget(g->json, "accessors");
    ac = jidx(accs, idx);
    if (!ac) return a;
    a.count = jint(jget(ac, "count"), 0);
    a.ctype = jint(jget(ac, "componentType"), 5126);
    a.normalized = jget(ac, "normalized") ? jget(ac, "normalized")->bval : 0;
    type = jstr(jget(ac, "type"), "SCALAR");
    if (strcmp(type, "SCALAR") == 0) a.ncomp = 1;
    else if (strncmp(type, "VEC", 3) == 0) a.ncomp = type[3] - 48;
    else if (strncmp(type, "MAT", 3) == 0) { int c = type[3] - 48; int r = (type[4] && type[4] >= 48) ? (type[4] - 48) : c; a.ncomp = c * r; }
    else a.ncomp = 1;
    switch (a.ctype) {
    case 5120: case 5121: compsize = 1; break;
    case 5122: case 5123: compsize = 2; break;
    case 5125: case 5126: compsize = 4; break;
    default: compsize = 4; break;
    }
    bvidx = jint(jget(ac, "bufferView"), -1);
    if (bvidx < 0) return a;
    bvs = jget(g->json, "bufferViews");
    bv = jidx(bvs, bvidx);
    if (!bv) return a;
    base = gltf_fetch_buffer(g, jint(jget(bv, "buffer"), 0), &base_len);
    if (!base) return a;
    stride = jint(jget(bv, "byteStride"), 0);
    if (stride <= 0) stride = compsize * a.ncomp;
    acc_off = jint(jget(bv, "byteOffset"), 0) + jint(jget(ac, "byteOffset"), 0);
    a.f = xmalloc(sizeof(float) * (size_t)a.count * (size_t)(a.ncomp > 0 ? a.ncomp : 1) + 4);
    if (a.ctype != 5126 || a.ncomp == 1) a.u = xmalloc(sizeof(unsigned int) * (size_t)a.count * (size_t)(a.ncomp > 0 ? a.ncomp : 1) + 4);
    for (i = 0; i < a.count; i++) {
        size_t row = (size_t)acc_off + (size_t)i * (size_t)stride;
        for (k = 0; k < a.ncomp; k++) {
            size_t off = row + (size_t)k * (size_t)compsize;
            float val = 0.0f;
            unsigned int uval = 0;
            if (off + (size_t)compsize > base_len) { val = 0; uval = 0; }
            else if (a.ctype == 5126) { float f; memcpy(&f, base + off, 4); val = f; uval = 0; }
            else if (a.ctype == 5125) { unsigned int u; memcpy(&u, base + off, 4); uval = u; val = (float)u; }
            else if (a.ctype == 5123) { unsigned short u; memcpy(&u, base + off, 2); uval = u; val = (float)u; }
            else if (a.ctype == 5121) { unsigned char u = base[off]; uval = u; val = (float)u; }
            else if (a.ctype == 5122) { short s; memcpy(&s, base + off, 2); uval = (unsigned int)(int)s; val = (float)s; }
            else { signed char s = (signed char)base[off]; uval = (unsigned int)(int)s; val = (float)s; }
            if (a.normalized) {
                if (a.ctype == 5121) val = val / 255.0f;
                else if (a.ctype == 5123) val = val / 65535.0f;
                else if (a.ctype == 5120) val = val / 127.0f;
                else if (a.ctype == 5122) val = val / 32767.0f;
            }
            a.f[(size_t)i * a.ncomp + k] = val;
            if (a.u) a.u[(size_t)i * a.ncomp + k] = uval;
        }
    }
    return a;
}

static void gltf_parse_meshes(gltf_t *g) {
    jval *meshes = jget(g->json, "meshes");
    int nm = jlen(meshes), i, j;
    g->mesh_count = nm;
    g->meshes = xcalloc((size_t)(nm ? nm : 1), sizeof(mesh_t));
    for (i = 0; i < nm; i++) {
        jval *m = jidx(meshes, i);
        jval *prims = jget(m, "primitives");
        int np = jlen(prims);
        mesh_t *mm = &g->meshes[i];
        mm->name = xstrdup(jstr(jget(m, "name"), "mesh"));
        mm->nprims = np;
        mm->prims = xcalloc((size_t)(np ? np : 1), sizeof(prim_t));
        for (j = 0; j < np; j++) {
            jval *p = jidx(prims, j);
            jval *attr = jget(p, "attributes");
            jval *tgts = jget(p, "targets");
            prim_t *pr = &mm->prims[j];
            acc_t ap, an, au, aj, aw, ai;
            int v, k, t, nt = jlen(tgts);
            memset(&ai, 0, sizeof(ai));
            memset(&aj, 0, sizeof(aj));
            memset(&aw, 0, sizeof(aw));
            memset(&an, 0, sizeof(an));
            memset(&au, 0, sizeof(au));
            pr->material = jint(jget(p, "material"), -1);
            pr->mode = jint(jget(p, "mode"), 4);
            pr->pos_acc = jint(jget(attr, "POSITION"), -1);
            ap = acc_decode(g, jint(jget(attr, "POSITION"), -1));
            if (jget(attr, "NORMAL")) an = acc_decode(g, jint(jget(attr, "NORMAL"), -1));
            if (jget(attr, "TEXCOORD_0")) au = acc_decode(g, jint(jget(attr, "TEXCOORD_0"), -1));
            if (jget(attr, "JOINTS_0")) aj = acc_decode(g, jint(jget(attr, "JOINTS_0"), -1));
            if (jget(attr, "WEIGHTS_0")) aw = acc_decode(g, jint(jget(attr, "WEIGHTS_0"), -1));
            if (jget(p, "indices")) ai = acc_decode(g, jint(jget(p, "indices"), -1));
            pr->vcount = ap.count;
            pr->pos = xcalloc((size_t)pr->vcount * 3 + 1, sizeof(float));
            pr->nrm = xcalloc((size_t)pr->vcount * 3 + 1, sizeof(float));
            pr->uv = xcalloc((size_t)pr->vcount * 2 + 1, sizeof(float));
            pr->joints = xcalloc((size_t)pr->vcount * 4 + 1, 1);
            pr->weights = xcalloc((size_t)pr->vcount * 4 + 1, sizeof(float));
            memcpy(pr->pos, ap.f, sizeof(float) * (size_t)pr->vcount * 3);
            if (an.f) memcpy(pr->nrm, an.f, sizeof(float) * (size_t)pr->vcount * 3);
            if (au.f) memcpy(pr->uv, au.f, sizeof(float) * (size_t)pr->vcount * 2);
            if (aj.f) {
                for (v = 0; v < pr->vcount * 4; v++) pr->joints[v] = (unsigned char)(aj.u ? aj.u[v] : (unsigned int)aj.f[v]);
                pr->has_skin = 1;
            }
            if (aw.f) memcpy(pr->weights, aw.f, sizeof(float) * (size_t)pr->vcount * 4);
            if (ai.count > 0) {
                pr->icount = ai.count;
                pr->idx = xcalloc((size_t)ai.count + 1, sizeof(unsigned int));
                for (v = 0; v < ai.count; v++) pr->idx[v] = ai.u ? ai.u[v] : (unsigned int)ai.f[v];
            } else { /* non indexed: generate */
                pr->icount = pr->vcount;
                pr->idx = xcalloc((size_t)pr->vcount + 1, sizeof(unsigned int));
                for (v = 0; v < pr->vcount; v++) pr->idx[v] = (unsigned int)v;
            }
            pr->ntarget = nt;
            if (nt > 0 && pr->shared == 0) {
                pr->tpos = xcalloc((size_t)nt * (size_t)pr->vcount * 3 + 1, sizeof(float));
                pr->tnrm = xcalloc((size_t)nt * (size_t)pr->vcount * 3 + 1, sizeof(float));
                for (t = 0; t < nt; t++) {
                    jval *tg = jidx(tgts, t);
                    if (jget(tg, "POSITION")) {
                        acc_t tp = acc_decode(g, jint(jget(tg, "POSITION"), -1));
                        int n = tp.count < pr->vcount ? tp.count : pr->vcount;
                        memcpy(pr->tpos + (size_t)t * (size_t)pr->vcount * 3, tp.f, sizeof(float) * (size_t)n * 3);
                        free(tp.f); free(tp.u);
                    }
                    if (jget(tg, "NORMAL")) {
                        acc_t tn = acc_decode(g, jint(jget(tg, "NORMAL"), -1));
                        int n = tn.count < pr->vcount ? tn.count : pr->vcount;
                        memcpy(pr->tnrm + (size_t)t * (size_t)pr->vcount * 3, tn.f, sizeof(float) * (size_t)n * 3);
                        free(tn.f); free(tn.u);
                    }
                }
            }
            pr->cpos = 0;
            pr->cnrm = 0;
            { const prim_t *src = 0;
              int a;
              for (a = 0; a < j; a++) if (mm->prims[a].pos_acc == pr->pos_acc && (int)mm->prims[a].vcount == (int)pr->vcount) { src = &mm->prims[a]; break; }
              if (src) {
                  pr->tpos = (float *)src->tpos; pr->tnrm = (float *)src->tnrm;
                  pr->cpos = (float *)src->cpos; pr->cnrm = (float *)src->cnrm;
                  pr->shared = 1;
              } else {
                  pr->cpos = xmalloc(sizeof(float) * (size_t)pr->vcount * 3 + 4);
                  pr->cnrm = xmalloc(sizeof(float) * (size_t)pr->vcount * 3 + 4);
                  memcpy(pr->cpos, pr->pos, sizeof(float) * (size_t)pr->vcount * 3);
                  memcpy(pr->cnrm, pr->nrm, sizeof(float) * (size_t)pr->vcount * 3);
              }
            }
            (void)k;
            free(ap.f); free(ap.u); free(an.f); free(an.u); free(au.f); free(au.u);
            free(aj.f); free(aj.u); free(aw.f); free(aw.u); free(ai.f); free(ai.u);
        }
        { /* global morph target names for this mesh */
            jval *pr0 = jidx(prims, 0);
            jval *ex = jget(pr0, "extras");
            jval *tn = jget(ex, "targetNames");
            int nt = jlen(tn);
            mm->ntarget_global = nt;
            if (nt > 0) {
                mm->target_global = xcalloc((size_t)nt, sizeof(int));
                for (j = 0; j < nt; j++) mm->target_global[j] = j;
            }
        }
    }
}

static void rgba_from_j(jval *a, float out[4], const float dflt[4]) {
    int i;
    for (i = 0; i < 4; i++) out[i] = dflt[i];
    if (!a || a->type != JARR) return;
    for (i = 0; i < 4 && i < a->n; i++) out[i] = (float)jnum_at(a, i, dflt[i]);
}

static void gltf_parse_materials(gltf_t *g) {
    jval *mats = jget(g->json, "materials");
    int nm = jlen(mats), i;
    const float white[4] = { 1, 1, 1, 1 };
    g->material_count = nm;
    g->materials = xcalloc((size_t)(nm ? nm : 1), sizeof(material_t));
    for (i = 0; i < nm; i++) {
        jval *m = jidx(mats, i);
        jval *pbr = jget(m, "pbrMetallicRoughness");
        jval *bct = jget(pbr, "baseColorTexture");
        material_t *mt = &g->materials[i];
        const char *am = jstr(jget(m, "alphaMode"), "OPAQUE");
        mt->tex = 0;
        rgba_from_j(jget(pbr, "baseColorFactor"), mt->base, white);
        mt->has_base_tex = bct ? 1 : 0;
        if (bct) mt->tex = (unsigned int)jint(jget(bct, "index"), 0);
        if (strcmp(am, "MASK") == 0) mt->alpha_mode = 1;
        else if (strcmp(am, "BLEND") == 0) mt->alpha_mode = 2;
        else mt->alpha_mode = 0;
        mt->alpha_cutoff = (float)jnum(jget(m, "alphaCutoff"), 0.5);
        mt->double_sided = jget(m, "doubleSided") ? jget(m, "doubleSided")->bval : 0;
        mt->cull = mt->double_sided ? 0 : 2;
        { jval *em = jget(m, "emissiveFactor");
          mt->emissive[0] = mt->emissive[1] = mt->emissive[2] = 0;
          if (em && em->type == JARR) {
              mt->emissive[0] = (float)jnum_at(em, 0, 0);
              mt->emissive[1] = (float)jnum_at(em, 1, 0);
              mt->emissive[2] = (float)jnum_at(em, 2, 0);
          }
        }
        mt->unlit = jget(jget(m, "extensions"), "KHR_materials_unlit") ? 1 : 0;
        mt->zwrite = (mt->alpha_mode == 2) ? 0 : 1;
        mt->srcalpha = 1; mt->dstalpha = (mt->alpha_mode == 2) ? 2 : 0; /* 1=one, 2=one-minus-src-alpha */
    }
    { /* VRM 0.x MToon extras: cull mode */
        jval *vrm = jget(jget(g->json, "extensions"), "VRM");
        jval *mps = jget(vrm, "materialProperties");
        int n2 = jlen(mps);
        if (n2 == nm) {
            for (i = 0; i < nm; i++) {
                jval *fp = jget(jidx(mps, i), "floatProperties");
                int cull = jint(jget(fp, "_CullMode"), -1);
                int blend = jint(jget(fp, "_BlendMode"), -1);
                if (cull == 0) g->materials[i].cull = 0;
                else if (cull == 1) g->materials[i].cull = 1;
                else if (cull == 2) g->materials[i].cull = 2;
                if (blend == 1) { g->materials[i].alpha_mode = 1; g->materials[i].zwrite = 1; }
                else if (blend >= 2) { g->materials[i].alpha_mode = 2; g->materials[i].zwrite = 0; }
                else if (blend == 0) { g->materials[i].alpha_mode = 0; g->materials[i].zwrite = 1; }
            }
        }
    }
}

static void gltf_parse_nodes(gltf_t *g) {
    jval *nodes = jget(g->json, "nodes");
    int n = jlen(nodes), i;
    g->node_count = n;
    g->nodes = xcalloc((size_t)(n ? n : 1), sizeof(gnode_t));
    for (i = 0; i < n; i++) {
        jval *nd = jidx(nodes, i);
        jval *ch = jget(nd, "children");
        gnode_t *gn = &g->nodes[i];
        int nc = jlen(ch), k;
        gn->name = xstrdup(jstr(jget(nd, "name"), ""));
        gn->t = jvec3(jget(nd, "translation"), v3(0, 0, 0));
        gn->s = jvec3(jget(nd, "scale"), v3(1, 1, 1));
        { jval *r = jget(nd, "rotation");
          if (r && r->type == JARR && r->n >= 4) {
              gn->r.x = (float)jnum_at(r, 0, 0); gn->r.y = (float)jnum_at(r, 1, 0);
              gn->r.z = (float)jnum_at(r, 2, 0); gn->r.w = (float)jnum_at(r, 3, 1);
              gn->r = quat_norm(gn->r);
          } else gn->r = quat_id();
        }
        gn->mesh = jint(jget(nd, "mesh"), -1);
        gn->skin = jint(jget(nd, "skin"), -1);
        gn->nchild = nc;
        if (nc > 0) {
            gn->children = xcalloc((size_t)nc, sizeof(int));
            for (k = 0; k < nc; k++) gn->children[k] = jint_at(ch, k, -1);
        }
        { jval *w = jget(nd, "weights");
          int nw = jlen(w);
          gn->nweights = nw;
          if (nw > 0) {
              gn->weights = xcalloc((size_t)nw, sizeof(float));
              for (k = 0; k < nw; k++) gn->weights[k] = (float)jnum_at(w, k, 0);
          }
        }
        { jval *m = jget(nd, "matrix");
          if (m && m->type == JARR && m->n == 16) {
              float mm[16]; int q;
              for (q = 0; q < 16; q++) mm[q] = (float)jnum_at(m, q, (q % 5 == 0) ? 1 : 0);
              gn->t = v3(mm[12], mm[13], mm[14]);
              { float r3[9];
                double sx = sqrt((double)mm[0] * mm[0] + (double)mm[1] * mm[1] + (double)mm[2] * mm[2]);
                double sy = sqrt((double)mm[4] * mm[4] + (double)mm[5] * mm[5] + (double)mm[6] * mm[6]);
                double sz = sqrt((double)mm[8] * mm[8] + (double)mm[9] * mm[9] + (double)mm[10] * mm[10]);
                if (sx < 1e-9) sx = 1;
                if (sy < 1e-9) sy = 1;
                if (sz < 1e-9) sz = 1;
                r3[0] = mm[0] / (float)sx; r3[1] = mm[1] / (float)sx; r3[2] = mm[2] / (float)sx;
                r3[3] = mm[4] / (float)sy; r3[4] = mm[5] / (float)sy; r3[5] = mm[6] / (float)sy;
                r3[6] = mm[8] / (float)sz; r3[7] = mm[9] / (float)sz; r3[8] = mm[10] / (float)sz;
                gn->r = quat_from_mat3(r3);
                gn->s = v3((float)sx, (float)sy, (float)sz);
              }
          }
        }
        gn->scene_node = -1;
    }
    /* parent links */
    g->parent = xcalloc((size_t)(n ? n : 1), sizeof(int));
    for (i = 0; i < n; i++) g->parent[i] = -1;
    for (i = 0; i < n; i++) {
        int k;
        for (k = 0; k < g->nodes[i].nchild; k++) {
            int c = g->nodes[i].children[k];
            if (c >= 0 && c < n) g->parent[c] = i;
        }
    }
    g->world = xcalloc((size_t)(n ? n : 1), sizeof(mat4));
    g->local = xcalloc((size_t)(n ? n : 1), sizeof(mat4));
    for (i = 0; i < n; i++) g->local[i] = mat4_trs(g->nodes[i].t, g->nodes[i].r, g->nodes[i].s);
    for (i = 0; i < n; i++) {
        int depth = 0, p = i;
        mat4 wm;
        mat4_ident(&wm);
        while (p >= 0 && depth < 1024) {
            wm = mat4_mul(g->local[p], wm);
            p = g->parent[p];
            depth++;
        }
        g->world[i] = wm;
    }
    g->node_world_ready = 1;
}

static void gltf_parse_skins(gltf_t *g) {
    jval *skins = jget(g->json, "skins");
    int n = jlen(skins), i, k;
    g->skin_count = n;
    g->skins = xcalloc((size_t)(n ? n : 1), sizeof(skin_t));
    for (i = 0; i < n; i++) {
        jval *s = jidx(skins, i);
        jval *js = jget(s, "joints");
        int nj = jlen(js);
        skin_t *sk = &g->skins[i];
        sk->njoints = nj;
        sk->joints = xcalloc((size_t)(nj ? nj : 1), sizeof(int));
        sk->ibm = xcalloc((size_t)(nj ? nj : 1), sizeof(mat4));
        sk->map_node_to_joint = xcalloc((size_t)(g->node_count ? g->node_count : 1), sizeof(int));
        for (k = 0; k < g->node_count; k++) sk->map_node_to_joint[k] = -1;
        for (k = 0; k < nj; k++) {
            sk->joints[k] = jint_at(js, k, -1);
            mat4_ident(&sk->ibm[k]);
            if (sk->joints[k] >= 0 && sk->joints[k] < g->node_count) sk->map_node_to_joint[sk->joints[k]] = k;
        }
        { jval *ibm = jget(s, "inverseBindMatrices");
          if (ibm) {
              acc_t a = acc_decode(g, jint(ibm, -1));
              int cnt = a.count < nj ? a.count : nj;
              for (k = 0; k < cnt; k++) memcpy(sk->ibm[k].m, a.f + (size_t)k * 16, sizeof(float) * 16);
              free(a.f); free(a.u);
          }
        }
        sk->joint_mat = xcalloc((size_t)(nj ? nj : 1), sizeof(mat4));
        sk->root = jint(jget(s, "skeleton"), -1);
    }
}

static int node_index_by_name(gltf_t *g, const char *name) {
    int i;
    for (i = 0; i < g->node_count; i++) if (strcmp(g->nodes[i].name, name) == 0) return i;
    return -1;
}
static int mesh_node(gltf_t *g, int mesh_idx) {
    int i;
    for (i = 0; i < g->node_count; i++) if (g->nodes[i].mesh == mesh_idx) return i;
    return -1;
}

static void vrm_parse(gltf_t *g) {
    jval *ext = jget(g->json, "extensions");
    jval *v1 = jget(ext, "VRMC_vrm");
    jval *v0 = jget(ext, "VRM");
    int i, k;
    for (i = 0; i < HB_COUNT; i++) g->vrm.bone_node[i] = -1;
    if (v1) {
        jval *hum = jget(v1, "humanoid");
        jval *bones = jget(hum, "humanBones");
        g->vrm.is_vrm0 = 0;
        for (i = 0; i < HB_COUNT; i++) {
            jval *b = jget(bones, hb_names[i]);
            if (b) g->vrm.bone_node[i] = jint(jget(b, "node"), -1);
        }
        { jval *meta = jget(v1, "meta");
          g->vrm.title = xstrdup(jstr(jget(meta, "name"), "vrm1 model"));
        }
        g->vrm.version = 1;
        { jval *ex = jget(v1, "expressions");
          jval *preset = jget(ex, "preset");
          jval *custom = jget(ex, "custom");
          jval *groups[2]; groups[0] = preset; groups[1] = custom;
          for (i = 0; i < EX_COUNT; i++) {
              jval *e;
              int gi;
              for (gi = 0; gi < 2; gi++) {
                  e = jget(groups[gi], ex_names1[i]);
                  if (e) break;
              }
              if (e == 0) continue;
              { jval *binds = jget(e, "morphTargetBinds");
                int nb = jlen(binds);
                if (nb > 0) {
                    expr_t *ex0 = &g->vrm.expr[i];
                    ex0->nbinds = nb;
                    ex0->binds = xcalloc((size_t)nb, sizeof(exbind_t));
                    ex0->is_binary = jget(e, "isBinary") ? jget(e, "isBinary")->bval : 0;
                    for (k = 0; k < nb; k++) {
                        jval *b = jidx(binds, k);
                        ex0->binds[k].node = jint(jget(b, "node"), -1);
                        ex0->binds[k].index = jint(jget(b, "index"), 0);
                        ex0->binds[k].weight = (float)jnum(jget(b, "weight"), 1.0);
                    }
                }
              }
          }
        }
    } else if (v0) {
        jval *hum = jget(v0, "humanoid");
        jval *bones = jget(hum, "humanBones");
        int nb = jlen(bones);
        g->vrm.is_vrm0 = 1;
        g->vrm.version = 0;
        for (k = 0; k < nb; k++) {
            jval *b = jidx(bones, k);
            const char *bn = jstr(jget(b, "bone"), "");
            int ni = jint(jget(b, "node"), -1);
            for (i = 0; i < HB_COUNT; i++) if (strcmp(bn, hb_names0[i]) == 0) { g->vrm.bone_node[i] = ni; break; }
        }
        { jval *meta = jget(v0, "meta");
          g->vrm.title = xstrdup(jstr(jget(meta, "title"), "vrm0 model"));
        }
        { jval *bm = jget(v0, "blendShapeMaster");
          jval *groups = jget(bm, "blendShapeGroups");
          int ng = jlen(groups);
          for (k = 0; k < ng; k++) {
              jval *e = jidx(groups, k);
              const char *pn = jstr(jget(e, "presetName"), "");
              const char *nm = jstr(jget(e, "name"), "");
              int slot = -1;
              jval *binds = jget(e, "binds");
              int nb2 = jlen(binds), q;
              for (i = 0; i < EX_COUNT; i++) {
                  if (strcmp(pn, ex_names0[i]) == 0 && pn[0]) { slot = i; break; }
                  if (strcmp(nm, ex_names0[i]) == 0 && nm[0]) { slot = i; break; }
              }
              if (slot < 0 || nb2 <= 0) continue;
              { expr_t *e0 = &g->vrm.expr[slot];
                if (e0->nbinds > 0) continue;
                e0->nbinds = nb2;
                e0->binds = xcalloc((size_t)nb2, sizeof(exbind_t));
                e0->is_binary = jget(e, "isBinary") ? jget(e, "isBinary")->bval : 0;
                for (q = 0; q < nb2; q++) {
                    jval *b = jidx(binds, q);
                    int mesh = jint(jget(b, "mesh"), -1);
                    e0->binds[q].node = mesh_node(g, mesh);
                    e0->binds[q].index = jint(jget(b, "index"), 0);
                    e0->binds[q].weight = (float)jnum(jget(b, "weight"), 100.0) / 100.0f;
                }
              }
          }
        }
    } else {
        g->vrm.is_vrm0 = 0;
        g->vrm.title = xstrdup("gltf model");
        g->vrm.version = -1;
    }
    /* fallback: resolve humanoid bones by node name */
    for (i = 0; i < HB_COUNT; i++) {
        if (g->vrm.bone_node[i] >= 0) continue;
        if (hb_names0[i][0] == 0) continue;
        g->vrm.bone_node[i] = node_index_by_name(g, hb_names[i]);
    }
    /* spring bones (vrm1): treat as the union of all spring joint nodes */
    {
        jval *spr = jget(ext, "VRMC_springBone");
        jval *colliders;
        (void)colliders;
        if (spr) {
            jval *js = jget(spr, "springs");
            int nj = jlen(js);
            int cnt = 0, q;
            for (q = 0; q < nj; q++) cnt += jlen(jget(jidx(js, q), "joints"));
            if (cnt > 0) {
                g->vrm.spring_nodes = xcalloc((size_t)cnt, sizeof(int));
                cnt = 0;
                for (q = 0; q < nj; q++) {
                    jval *jj = jget(jidx(js, q), "joints");
                    int m = jlen(jj), r;
                    for (r = 0; r < m; r++) g->vrm.spring_nodes[cnt++] = jint(jget(jidx(jj, r), "node"), -1);
                }
                g->vrm.nspring = cnt;
            }
        }
    }
}

/* ==========================================================================
 * 7. animation : bone rotations, expressions, skinning + morphing
 * ========================================================================== */

/* pose inputs produced by the face tracker (or idle animation) */
typedef struct {
    float expr[EX_COUNT];        /* 0..1 weights */
    quat head_rot;               /* additional head rotation */
    quat neck_rot;               /* small extra neck rotation */
    quat eye_rot[2];             /* left,right eye rotations */
    float body_yaw;
    int face_only;              /* fixed lowered arms, face tracking only */
} pose_t;

static void pose_reset(pose_t *p) {
    memset(p, 0, sizeof(*p));
    p->head_rot = quat_id();
    p->neck_rot = quat_id();
    p->eye_rot[0] = quat_id();
    p->eye_rot[1] = quat_id();
}

static void gltf_update_world(gltf_t *g) {
    int i;
    for (i = 0; i < g->node_count; i++)
        g->local[i] = mat4_trs(g->nodes[i].t, g->nodes[i].r, g->nodes[i].s);
    for (i = 0; i < g->node_count; i++) {
        int depth = 0, p = i;
        mat4 wm;
        mat4_ident(&wm);
        while (p >= 0 && depth < 1024) {
            wm = mat4_mul(g->local[p], wm);
            p = g->parent[p];
            depth++;
        }
        g->world[i] = wm;
    }
}


/* Kalidoface zt(): set a bone to an ABSOLUTE Euler rotation (not
 * composed) with a weighted slerp, exactly as in the reference:
 *   t = 0.04 + dt*4, a = .6 + clamp(|(i.x+i.y+i.z)*40|,0,1)*.4
 *   w = clamp(t*a,0,1), i = target^-1 * bone, bone = slerp(bone,target,w)
 * Replacing instead of compounding keeps the motion small. */

/* Keep the arms straight down in face-only mode.  VRM 0.x faces -Z and its
 * canonical left arm points towards -X; VRM 1.0 reverses that convention.
 * Rotate both upper arms towards -Y, while lower arms and hands retain their
 * model rest rotations and are never touched by the face tracker. */
static void gltf_apply_faceonly_arms(gltf_t *g)
{
    static const int bones[2] = { HB_LEFTUPPERARM, HB_RIGHTUPPERARM };
    float sign = g->vrm.is_vrm0 ? 1.0f : -1.0f;
    int i;
    for (i = 0; i < 2; i++) {
        int node = g->vrm.bone_node[bones[i]];
        float angle = (i == 0 ? sign : -sign) * 1.25f;
        if (node >= 0 && node < g->node_count)
            g->nodes[node].r = quat_mul(g->nodes[node].r,
                                        quat_axis_angle(v3(0, 0, 1), angle));
    }
}

/* apply facial pose to node rotations and expression morph weights */
static void gltf_apply_pose(gltf_t *g, pose_t *p) {
    int i;
    int hb = g->vrm.bone_node[HB_HEAD];
    int eL = g->vrm.bone_node[HB_LEFTEYE];
    int eR = g->vrm.bone_node[HB_RIGHTEYE];
    int hips = g->vrm.bone_node[HB_HIPS];
    int nk = g->vrm.bone_node[HB_NECK];
    for (i = 0; i < g->node_count; i++) {
        jval *nd = jidx(jget(g->json, "nodes"), i);
        g->nodes[i].r = quat_id();
        if (nd) {
            jval *r = jget(nd, "rotation");
            if (r && r->type == JARR && r->n >= 4) {
                g->nodes[i].r.x = (float)jnum_at(r, 0, 0); g->nodes[i].r.y = (float)jnum_at(r, 1, 0);
                g->nodes[i].r.z = (float)jnum_at(r, 2, 0); g->nodes[i].r.w = (float)jnum_at(r, 3, 1);
                g->nodes[i].r = quat_norm(g->nodes[i].r);
            }
        }
    }
    {   int k;
        for (k = 0; k < EX_COUNT; k++) {
            if (p->expr[k] < 0.0f) p->expr[k] = 0.0f;
            if (p->expr[k] > 1.0f) p->expr[k] = 1.0f;
        }
    }
    if (hb >= 0 && hb < g->node_count) g->nodes[hb].r = quat_mul(g->nodes[hb].r, p->head_rot);
    if (nk >= 0 && nk < g->node_count) g->nodes[nk].r = quat_mul(g->nodes[nk].r, p->neck_rot);
    /* Eye bones are NOT rotated: the iris and highlight are separate primitives and rotating the eye joint drags them out of the socket. Kalidoface also leaves them alone unless pupil tracking is on. */
    (void)eL;
    (void)eR;
    if (p->face_only) gltf_apply_faceonly_arms(g);
    if (hips >= 0 && hips < g->node_count) {
        g->nodes[hips].r = quat_mul(g->nodes[hips].r,
                                    quat_axis_angle(v3(0, 1, 0), p->face_only ? 0.0f : p->body_yaw));
    }
    gltf_update_world(g);
}

/* build mesh morph offset table and the per node weight buffer */
static void gltf_init_morph(gltf_t *g) {
    int i, total = 0;
    g->morph_off = xcalloc((size_t)(g->mesh_count ? g->mesh_count : 1), sizeof(int));
    for (i = 0; i < g->mesh_count; i++) {
        g->morph_off[i] = total;
        total += g->meshes[i].ntarget_global;
    }
    g->morph_total = total;
    g->morph_w = xcalloc((size_t)(total ? total : 1), sizeof(float));
    g->node_mesh_w = xcalloc((size_t)(g->node_count ? g->node_count : 1), sizeof(float *));
    for (i = 0; i < g->node_count; i++) {
        int mi = g->nodes[i].mesh;
        if (mi >= 0 && mi < g->mesh_count) {
            int nt = g->meshes[mi].ntarget_global;
            g->node_mesh_w[i] = xcalloc((size_t)(nt ? nt : 1), sizeof(float));
        }
    }
}

/* translate expression weights into per-target mesh weights */
static void gltf_collect_weights(gltf_t *g, pose_t *p) {
    int i, e;
    for (i = 0; i < g->morph_total; i++) g->morph_w[i] = 0;
    for (e = 0; e < EX_COUNT; e++) {
        float wv = p->expr[e];
        expr_t *ex = &g->vrm.expr[e];
        int b;
        if (wv <= 0.0001f || ex->nbinds <= 0) continue;
        if (ex->is_binary) wv = 1.0f;
        for (b = 0; b < ex->nbinds; b++) {
            int node = ex->binds[b].node;
            int mi, idx = ex->binds[b].index;
            if (node < 0 || node >= g->node_count) continue;
            mi = g->nodes[node].mesh;
            if (mi < 0 || mi >= g->mesh_count) continue;

            if (idx < 0 || idx >= g->meshes[mi].ntarget_global) continue;
            g->morph_w[g->morph_off[mi] + idx] += wv * ex->binds[b].weight;
        }
    }
    for (i = 0; i < g->node_count; i++) if (g->node_mesh_w[i]) {
        int mi = g->nodes[i].mesh, k, nt = g->meshes[mi].ntarget_global;
        for (k = 0; k < nt; k++) g->node_mesh_w[i][k] = g->morph_w[g->morph_off[mi] + k];
    }
}

/* compute joint matrices for one skin and a culling/bounds box */
static void skin_update_joints(gltf_t *g, int skin_idx) {
    skin_t *sk;
    int k;
    if (skin_idx < 0 || skin_idx >= g->skin_count) return;
    sk = &g->skins[skin_idx];
    for (k = 0; k < sk->njoints; k++) {
        int node = sk->joints[k];
        mat4 wm;
        mat4_ident(&wm);
        if (node >= 0 && node < g->node_count) wm = g->world[node];
        sk->joint_mat[k] = mat4_mul(wm, sk->ibm[k]);
    }
}

static vec3 skin_vec(mat4 m, vec3 p) {
    return v3(m.m[0] * p.x + m.m[4] * p.y + m.m[8] * p.z,
              m.m[1] * p.x + m.m[5] * p.y + m.m[9] * p.z,
              m.m[2] * p.x + m.m[6] * p.y + m.m[10] * p.z);
}

/* Positions need the full affine transform.  Dropping the joint matrix
 * translation rotates vertices around the model origin instead of the bone,
 * which makes the head fly away from the body as soon as a joint rotates.
 * Normals must continue to use skin_vec(), since directions have no offset. */
static vec3 skin_point(mat4 m, vec3 p) {
    vec3 r = skin_vec(m, p);
    r.x += m.m[12]; r.y += m.m[13]; r.z += m.m[14];
    return r;
}

static void prim_skin(prim_t *pr, skin_t *sk, float *w) {
    int v, j, t, nt = pr->ntarget;
    if (pr->shared) return; /* computed by the primitive owning the buffers */
    if (nt > 0) {
        for (v = 0; v < pr->vcount * 3; v++) pr->cpos[v] = pr->pos[v];
        if (nt > 0 && w) {
            for (t = 0; t < nt; t++) {
                float ww = w[t];
                const float *tp;
                if (fabsf(ww) < 1e-6f) continue;
                tp = pr->tpos + (size_t)t * (size_t)pr->vcount * 3;
                for (v = 0; v < pr->vcount * 3; v++) pr->cpos[v] += tp[v] * ww;
            }
        }
        memcpy(pr->cnrm, pr->nrm, sizeof(float) * (size_t)pr->vcount * 3);
        if (w) {
            int any = 0;
            for (t = 0; t < nt; t++) if (fabsf(w[t]) > 1e-6f) any = 1;
            if (any) {
                for (v = 0; v < pr->vcount * 3; v++) pr->cnrm[v] = 0;
                for (t = 0; t < nt; t++) {
                    float ww = w[t];
                    const float *tn;
                    if (fabsf(ww) < 1e-6f) continue;
                    tn = pr->tnrm + (size_t)t * (size_t)pr->vcount * 3;
                    for (v = 0; v < pr->vcount * 3; v++) pr->cnrm[v] += tn[v] * ww;
                    (void)any;
                }
                for (v = 0; v < pr->vcount; v++) {
                    vec3 n = v3(pr->cnrm[v * 3], pr->cnrm[v * 3 + 1], pr->cnrm[v * 3 + 2]);
                    n = v3norm(v3add(n, v3(pr->nrm[v * 3], pr->nrm[v * 3 + 1], pr->nrm[v * 3 + 2])));
                    pr->cnrm[v * 3] = n.x; pr->cnrm[v * 3 + 1] = n.y; pr->cnrm[v * 3 + 2] = n.z;
                }
            }
        }
    } else {
        memcpy(pr->cpos, pr->pos, sizeof(float) * (size_t)pr->vcount * 3);
        memcpy(pr->cnrm, pr->nrm, sizeof(float) * (size_t)pr->vcount * 3);
    }
    /* skinning */
    if (sk && pr->has_skin) {
        for (v = 0; v < pr->vcount; v++) {
            vec3 p = v3(pr->cpos[v * 3], pr->cpos[v * 3 + 1], pr->cpos[v * 3 + 2]);
            vec3 n = v3(pr->cnrm[v * 3], pr->cnrm[v * 3 + 1], pr->cnrm[v * 3 + 2]);
            vec3 pacc = v3(0, 0, 0), nacc = v3(0, 0, 0);
            for (j = 0; j < 4; j++) {
                float wt = pr->weights[v * 4 + j];
                int ji = pr->joints[v * 4 + j];
                if (wt <= 0.0f) continue;
                if (ji >= sk->njoints) continue;
                {
                    mat4 *jm = &sk->joint_mat[ji];
                    pacc = v3add(pacc, v3scale(skin_point(*jm, p), wt));
                    nacc = v3add(nacc, v3scale(skin_vec(*jm, n), wt));
                }
            }
            pr->cpos[v * 3] = pacc.x; pr->cpos[v * 3 + 1] = pacc.y; pr->cpos[v * 3 + 2] = pacc.z;
            pr->cnrm[v * 3] = nacc.x; pr->cnrm[v * 3 + 1] = nacc.y; pr->cnrm[v * 3 + 2] = nacc.z;
        }
    }
}

/* physics: spring bones lag behind motion with a damped angular inertia */
static void gltf_relax_springs(gltf_t *g, float dt) {
    int i, n = g->vrm.nspring;
    float k = 1.0f - expf(-3.5f * dt);
    if (k < 0.02f) k = 0.02f;
    for (i = 0; i < n; i++) {
        int node = g->vrm.spring_nodes[i];
        quat q;
        if (node < 0 || node >= g->node_count) continue;
        q = g->nodes[node].r;
        if (q.x == 0.0f && q.y == 0.0f && q.z == 0.0f) continue;
        q.x *= (1.0f - k); q.y *= (1.0f - k); q.z *= (1.0f - k);
        q.w = sqrtf(fmaxf(0.0001f, 1.0f - q.x * q.x - q.y * q.y - q.z * q.z));
        g->nodes[node].r = quat_norm(q);
    }
}

static void gltf_skin_all(gltf_t *g) {
    int i, j;
    for (i = 0; i < g->skin_count; i++) skin_update_joints(g, i);
    for (i = 0; i < g->node_count; i++) {
        int mi = g->nodes[i].mesh;
        int si = g->nodes[i].skin;
        mesh_t *m;
        float *w;
        if (mi < 0 || mi >= g->mesh_count) continue;
        m = &g->meshes[mi];
        w = g->node_mesh_w ? g->node_mesh_w[i] : 0;
        for (j = 0; j < m->nprims; j++) {
            prim_t *pr = &m->prims[j];
            skin_t *sk = (si >= 0 && si < g->skin_count) ? &g->skins[si] : 0;
            prim_skin(pr, sk, w);
            if (pr->shared) continue;
            { /* expand bounds for camera framing */
                int v;
                if (g->bmax.x < g->bmin.x) { g->bmin = g->bmax = v3(0,0,0); }
                for (v = 0; v < pr->vcount; v++) {
                    vec3 p = v3(pr->cpos[v * 3], pr->cpos[v * 3 + 1], pr->cpos[v * 3 + 2]);
                    if (p.x < g->bmin.x) g->bmin.x = p.x;
                    if (p.y < g->bmin.y) g->bmin.y = p.y;
                    if (p.z < g->bmin.z) g->bmin.z = p.z;
                    if (p.x > g->bmax.x) g->bmax.x = p.x;
                    if (p.y > g->bmax.y) g->bmax.y = p.y;
                    if (p.z > g->bmax.z) g->bmax.z = p.z;
                }
            }
        }
    }
    g->bounds_ready = 1;
}

/* ==========================================================================
 * 8. OpenGL renderer
 * ========================================================================== */
typedef struct {
    unsigned int prog;
    int u_mvp, u_mv, u_tex, u_alpha, u_cutoff, u_alphamode, u_basecolor, u_emissive, u_skin, u_unlit;
} mesh_shader_t;

static unsigned int gl_compile(const char *vs, const char *fs, const char *name) {
    GLuint v = glCreateShader(GL_VERTEX_SHADER);
    GLuint f = glCreateShader(GL_FRAGMENT_SHADER);
    GLuint p; GLint ok = 0;
    const char *src; char logs[4096];
    src = vs; glShaderSource(v, 1, &src, 0); glCompileShader(v);
    glGetShaderiv(v, GL_COMPILE_STATUS, &ok);
    if (!ok) { glGetShaderInfoLog(v, sizeof(logs), 0, logs); msg("%s vs: %s", name, logs); }
    src = fs; glShaderSource(f, 1, &src, 0); glCompileShader(f);
    glGetShaderiv(f, GL_COMPILE_STATUS, &ok);
    if (!ok) { glGetShaderInfoLog(f, sizeof(logs), 0, logs); msg("%s fs: %s", name, logs); }
    p = glCreateProgram();
    glAttachShader(p, v); glAttachShader(p, f);
    glBindAttribLocation(p, 0, "a_pos");
    glBindAttribLocation(p, 1, "a_nrm");
    glBindAttribLocation(p, 2, "a_uv");
    glLinkProgram(p);
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    if (!ok) { glGetProgramInfoLog(p, sizeof(logs), 0, logs); msg("%s link: %s", name, logs); }
    glDeleteShader(v); glDeleteShader(f);
    return p;
}
static const char *MESH_VS =
    "#version 330 core\n"
    "layout(location=0) in vec3 a_pos;\n"
    "layout(location=1) in vec3 a_nrm;\n"
    "layout(location=2) in vec2 a_uv;\n"
    "uniform mat4 u_mvp;\n"
    "uniform mat4 u_mv;\n"
    "out vec3 v_nrm; out vec2 v_uv; out vec3 v_pos;\n"
    "void main(){ v_uv=a_uv; v_nrm=mat3(u_mv)*a_nrm; v_pos=(u_mv*vec4(a_pos,1.0)).xyz; gl_Position=u_mvp*vec4(a_pos,1.0); }\n";

static const char *MESH_FS =
    "#version 330 core\n"
    "in vec3 v_nrm; in vec2 v_uv; in vec3 v_pos;\n"
    "uniform sampler2D u_tex;\n"
    "uniform vec4 u_basecolor;\n"
    "uniform vec3 u_emissive;\n"
    "uniform float u_cutoff;\n"
    "uniform int u_alphamode; /* 0 opaque, 1 mask, 2 blend */\n"
    "uniform int u_unlit;\n"
    "out vec4 frag;\n"
    "void main(){\n"
    "  vec4 c = texture(u_tex, v_uv) * u_basecolor;\n"
    "  if (u_alphamode == 1 && c.a < u_cutoff) discard;\n"
    "  if (u_alphamode == 0) c.a = u_basecolor.a;\n"
    "  vec3 n = normalize(v_nrm);\n"
    "  vec3 ld = normalize(vec3(0.35, 0.55, 0.75));\n"
    "  float diff = max(dot(n, ld), 0.0);\n"
    "  float back = max(dot(n, normalize(vec3(-0.4, 0.2, -0.8))), 0.0);\n"
    "  float amb = 0.62;\n"
    "  vec3 shade; if (u_unlit == 1) shade = vec3(1.0); else shade = vec3(amb + diff * 0.55 + back * 0.18);\n"
    "  vec3 col = c.rgb * shade + u_emissive * c.rgb;\n"
    "  frag = vec4(col, c.a);\n"
    "}\n";

static const char *LINE_VS =
    "#version 330 core\n"
    "layout(location=0) in vec3 a_pos;\n"
    "layout(location=1) in vec4 a_col;\n"
    "uniform mat4 u_mvp;\n"
    "out vec4 v_col;\n"
    "void main(){ v_col=a_col; gl_Position=u_mvp*vec4(a_pos,1.0); }\n";

static const char *LINE_FS =
    "#version 330 core\n"
    "in vec4 v_col; out vec4 frag;\n"
    "void main(){ frag=v_col; }\n";

static const char *TEX_VS =
    "#version 330 core\n"
    "layout(location=0) in vec2 a_pos;\n"
    "layout(location=1) in vec2 a_uv;\n"
    "uniform mat4 u_proj;\n"
    "out vec2 v_uv;\n"
    "void main(){ v_uv=a_uv; gl_Position=u_proj*vec4(a_pos,0.0,1.0); }\n";

static const char *TEX_FS =
    "#version 330 core\n"
    "in vec2 v_uv; out vec4 frag;\n"
    "uniform sampler2D u_tex; uniform int u_mode; /* 0=cam 1=text */\n"
    "uniform vec4 u_color;\n"
    "void main(){\n"
    "  if (u_mode == 0) { frag = vec4(texture(u_tex, v_uv).rgb, 1.0); }\n"
    "  else { vec4 c = texture(u_tex, v_uv); frag = vec4(u_color.rgb, c.a * u_color.a); }\n"
    "}\n";

typedef struct {
    mesh_shader_t mesh;
    unsigned int line_prog, line_vao, line_vbo;
    unsigned int tex_prog, tex_vao, tex_vbo;
    int line_u_mvp, tex_u_tex, tex_u_mode, tex_u_color, tex_u_proj;
} renderer_t;

static renderer_t R;

static void renderer_init(void) {
    R.mesh.prog = gl_compile(MESH_VS, MESH_FS, "mesh");
    R.mesh.u_mvp = glGetUniformLocation(R.mesh.prog, "u_mvp");
    R.mesh.u_mv = glGetUniformLocation(R.mesh.prog, "u_mv");
    R.mesh.u_tex = glGetUniformLocation(R.mesh.prog, "u_tex");
    R.mesh.u_basecolor = glGetUniformLocation(R.mesh.prog, "u_basecolor");
    R.mesh.u_emissive = glGetUniformLocation(R.mesh.prog, "u_emissive");
    R.mesh.u_cutoff = glGetUniformLocation(R.mesh.prog, "u_cutoff");
    R.mesh.u_alphamode = glGetUniformLocation(R.mesh.prog, "u_alphamode");
    R.mesh.u_unlit = glGetUniformLocation(R.mesh.prog, "u_unlit");
    R.line_prog = gl_compile(LINE_VS, LINE_FS, "line");
    R.line_u_mvp = glGetUniformLocation(R.line_prog, "u_mvp");
    glGenVertexArrays(1, &R.line_vao);
    glGenBuffers(1, &R.line_vbo);
    glBindVertexArray(R.line_vao);
    glBindBuffer(GL_ARRAY_BUFFER, R.line_vbo);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(float) * 7, (void *)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(float) * 7, (void *)(sizeof(float) * 3));
    glBindVertexArray(0);
    R.tex_prog = gl_compile(TEX_VS, TEX_FS, "tex");
    R.tex_u_tex = glGetUniformLocation(R.tex_prog, "u_tex");
    R.tex_u_mode = glGetUniformLocation(R.tex_prog, "u_mode");
    R.tex_u_color = glGetUniformLocation(R.tex_prog, "u_color");
    R.tex_u_proj = glGetUniformLocation(R.tex_prog, "u_proj");
    glGenVertexArrays(1, &R.tex_vao);
    glGenBuffers(1, &R.tex_vbo);
    glBindVertexArray(R.tex_vao);
    glBindBuffer(GL_ARRAY_BUFFER, R.tex_vbo);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(float) * 4, (void *)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(float) * 4, (void *)(sizeof(float) * 2));
    glBindVertexArray(0);
}

static unsigned int tex_make_rgba(const unsigned char *px, int w, int h, int comp, int mip) {
    unsigned int t; unsigned char *rgba; int i, n;
    if (!px || w <= 0 || h <= 0) return 0;
    n = w * h;
    rgba = xmalloc((size_t)n * 4 + 4);
    if (comp == 4) memcpy(rgba, px, (size_t)n * 4);
    else if (comp == 3) {
        for (i = 0; i < n; i++) {
            rgba[i * 4] = px[i * 3]; rgba[i * 4 + 1] = px[i * 3 + 1]; rgba[i * 4 + 2] = px[i * 3 + 2];
            rgba[i * 4 + 3] = 255;
        }
    } else { for (i = 0; i < n * 4; i++) rgba[i] = 255; }
    glGenTextures(1, &t);
    glBindTexture(GL_TEXTURE_2D, t);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, mip ? GL_LINEAR_MIPMAP_LINEAR : GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    if (mip) glGenerateMipmap(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, 0);
    free(rgba);
    return t;
}

static unsigned int tex_white(void) {
    static unsigned int t = 0;
    if (t == 0) { unsigned char px[16]; int i; for (i = 0; i < 16; i++) px[i] = 255; t = tex_make_rgba(px, 2, 2, 4, 0); }
    return t;
}

/* decode all glTF images into GL textures, in order of the images array */
static texture_t *tex_load_all(gltf_t *g, int *out_n) {
    jval *imgs = jget(g->json, "images");
    jval *bvs = jget(g->json, "bufferViews");
    jval *texs = jget(g->json, "textures");
    int ni = jlen(imgs), nt = jlen(texs), i;
    texture_t *ti = xcalloc((size_t)(ni ? ni : 1), sizeof(texture_t));
    texture_t *tt = xcalloc((size_t)(nt ? nt : 1), sizeof(texture_t));
    for (i = 0; i < ni; i++) {
        jval *im = jidx(imgs, i);
        const char *uri = jstr(jget(im, "uri"), 0);
        int bvi = jint(jget(im, "bufferView"), -1);
        unsigned char *data = 0;
        size_t len = 0;
        image_t *dec;
        if (uri) {
            if (strncmp(uri, "data:", 5) == 0) {
                const char *comma = strchr(uri, 44);
                data = base64_decode(comma + 1, strlen(comma + 1), &len);
            } else {
                char *path = xstrdup(g->path), *dir = dirname(path);
                char *full = xmalloc(strlen(dir) + strlen(uri) + 2);
                sprintf(full, "%s/%s", dir, uri);
                data = read_file(full, &len);
                free(full); free(path);
            }
        } else if (bvi >= 0) {
            jval *bv = jidx(bvs, bvi);
            unsigned char *base = gltf_fetch_buffer(g, jint(jget(bv, "buffer"), 0), &len);
            size_t off = (size_t)jint(jget(bv, "byteOffset"), 0);
            size_t blen = (size_t)jint(jget(bv, "byteLength"), 0);
            if (base && off + blen <= len) {
                data = xmalloc(blen + 1);
                memcpy(data, base + off, blen);
                len = blen;
            }
        }
        if (!data) continue;
        dec = image_decode(data, len);
        free(data);
        if (!dec) continue;
        ti[i].tex = tex_make_rgba(dec->px, dec->w, dec->h, dec->comp, 1);
        ti[i].w = dec->w; ti[i].h = dec->h;
        free(dec->px); free(dec);
    }
    for (i = 0; i < nt; i++) {
        int src = jint(jget(jidx(texs, i), "source"), -1);
        if (src >= 0 && src < ni) tt[i] = ti[src];
    }
    *out_n = nt;
    return tt;
}

/* upload the CPU buffer as interleaved VBO per primitive and create a VAO */
static void prim_upload(prim_t *pr) {
    size_t stride, total;
    float *buf;
    int v;
    if (pr->vao != 0) return;
    stride = sizeof(float) * 8;
    total = (size_t)pr->vcount * stride;
    buf = xmalloc(total + 4);
    for (v = 0; v < pr->vcount; v++) {
        float *o = buf + (size_t)v * 8;
        o[0] = pr->cpos[v * 3]; o[1] = pr->cpos[v * 3 + 1]; o[2] = pr->cpos[v * 3 + 2];
        o[3] = pr->cnrm[v * 3]; o[4] = pr->cnrm[v * 3 + 1]; o[5] = pr->cnrm[v * 3 + 2];
        o[6] = pr->uv[v * 2]; o[7] = pr->uv[v * 2 + 1];
    }
    glGenVertexArrays(1, &pr->vao);
    glGenBuffers(1, &pr->vbo);
    glBindVertexArray(pr->vao);
    glBindBuffer(GL_ARRAY_BUFFER, pr->vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)total, buf, GL_DYNAMIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, (GLsizei)stride, (void *)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, (GLsizei)stride, (void *)(sizeof(float) * 3));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, (GLsizei)stride, (void *)(sizeof(float) * 6));
    glGenBuffers(1, &pr->ibo);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, pr->ibo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER, (GLsizeiptr)(sizeof(unsigned int) * (size_t)pr->icount), pr->idx, GL_STATIC_DRAW);
    glBindVertexArray(0);
    free(buf);
}

static void prim_update_vbo(prim_t *pr) {
    float *buf; size_t stride, total; int v;
    if (!pr->vao) return;
    stride = sizeof(float) * 8;
    total = (size_t)pr->vcount * stride;
    buf = xmalloc(total + 4);
    for (v = 0; v < pr->vcount; v++) {
        float *o = buf + (size_t)v * 8;
        o[0] = pr->cpos[v * 3]; o[1] = pr->cpos[v * 3 + 1]; o[2] = pr->cpos[v * 3 + 2];
        o[3] = pr->cnrm[v * 3]; o[4] = pr->cnrm[v * 3 + 1]; o[5] = pr->cnrm[v * 3 + 2];
        o[6] = pr->uv[v * 2]; o[7] = pr->uv[v * 2 + 1];
    }
    glBindBuffer(GL_ARRAY_BUFFER, pr->vbo);
    glBufferSubData(GL_ARRAY_BUFFER, 0, (GLsizeiptr)total, buf);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    free(buf);
}

typedef struct {
    float m[16];
} matf;

static void mesh_draw_prim(gltf_t *g, prim_t *pr, texture_t *textures, int ntex,
                           mat4 vp, const float modelrot_y, int update) {
    material_t *mt;
    if (pr->vcount <= 0 || pr->icount <= 0) return;
    if (pr->vao == 0) prim_upload(pr);
    else if (update) prim_update_vbo(pr);
    mt = (pr->material >= 0 && pr->material < g->material_count) ? &g->materials[pr->material] : 0;
    glUseProgram(R.mesh.prog);
    { mat4 rot; float rm[9]; quat q; q = quat_axis_angle(v3(0,1,0), modelrot_y); quat_to_mat3(q, rm);
      mat4_ident(&rot);
      rot.m[0]=rm[0]; rot.m[1]=rm[1]; rot.m[2]=rm[2]; rot.m[4]=rm[3]; rot.m[5]=rm[4]; rot.m[6]=rm[5];
      rot.m[8]=rm[6]; rot.m[9]=rm[7]; rot.m[10]=rm[8];
      glUniformMatrix4fv(R.mesh.u_mv, 1, GL_FALSE, rot.m);
      glUniformMatrix4fv(R.mesh.u_mvp, 1, GL_FALSE, mat4_mul(vp, rot).m);
    }
    if (mt) {
        glUniform4f(R.mesh.u_basecolor, mt->base[0], mt->base[1], mt->base[2], mt->base[3]);
        glUniform3f(R.mesh.u_emissive, mt->emissive[0], mt->emissive[1], mt->emissive[2]);
        glUniform1f(R.mesh.u_cutoff, mt->alpha_cutoff);
        glUniform1i(R.mesh.u_alphamode, mt->alpha_mode);
        glUniform1i(R.mesh.u_unlit, mt->unlit);
        glActiveTexture(GL_TEXTURE0);
        if (mt->has_base_tex && (int)mt->tex < ntex && textures[mt->tex].tex) glBindTexture(GL_TEXTURE_2D, textures[mt->tex].tex);
        else glBindTexture(GL_TEXTURE_2D, tex_white());
        glUniform1i(R.mesh.u_tex, 0);
        if (mt->alpha_mode == 2) {
            glEnable(GL_BLEND);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            glDepthMask(GL_FALSE);
        } else {
            glDisable(GL_BLEND);
            glDepthMask(GL_TRUE);
        }
        if (mt->cull == 0) glDisable(GL_CULL_FACE); else { glEnable(GL_CULL_FACE); glCullFace(mt->cull == 1 ? GL_FRONT : GL_BACK); }
    } else {
        glUniform4f(R.mesh.u_basecolor, 0.8f, 0.8f, 0.8f, 1.0f);
        glUniform3f(R.mesh.u_emissive, 0, 0, 0);
        glUniform1f(R.mesh.u_cutoff, 0.5f);
        glUniform1i(R.mesh.u_alphamode, 0);
        glUniform1i(R.mesh.u_unlit, 0);
        glBindTexture(GL_TEXTURE_2D, tex_white());
        glDisable(GL_BLEND); glDepthMask(GL_TRUE); glDisable(GL_CULL_FACE);
    }
    glBindVertexArray(pr->vao);
    { GLenum mode = GL_TRIANGLES;
      if (pr->mode == 0) mode = GL_POINTS; else if (pr->mode == 1) mode = GL_LINES;
      else if (pr->mode == 2) mode = GL_LINE_LOOP; else if (pr->mode == 3) mode = GL_LINE_STRIP;
      glDrawElements(mode, pr->icount, GL_UNSIGNED_INT, 0);
    }
    glBindVertexArray(0);
}

static void gltf_draw(gltf_t *g, texture_t *textures, int ntex, mat4 vp, int update) {
    int i, j;
    float rot = g->vrm.is_vrm0 ? PI_F : 0.0f; /* VRM0 models face -Z */
    /* opaque first */
    for (i = 0; i < g->node_count; i++) {
        int mi = g->nodes[i].mesh;
        mesh_t *m;
        if (mi < 0 || mi >= g->mesh_count) continue;
        m = &g->meshes[mi];
        for (j = 0; j < m->nprims; j++) {
            prim_t *pr = &m->prims[j];
            material_t *mt = (pr->material >= 0 && pr->material < g->material_count) ? &g->materials[pr->material] : 0;
            if (mt && mt->alpha_mode == 2) continue;
            mesh_draw_prim(g, pr, textures, ntex, vp, rot, update);
        }
    }
    for (i = 0; i < g->node_count; i++) {
        int mi = g->nodes[i].mesh;
        mesh_t *m;
        if (mi < 0 || mi >= g->mesh_count) continue;
        m = &g->meshes[mi];
        for (j = 0; j < m->nprims; j++) {
            prim_t *pr = &m->prims[j];
            material_t *mt = (pr->material >= 0 && pr->material < g->material_count) ? &g->materials[pr->material] : 0;
            if (mt && mt->alpha_mode == 2) mesh_draw_prim(g, pr, textures, ntex, vp, rot, update);
        }
    }
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glDisable(GL_CULL_FACE);
}

static gltf_t *gltf_load(const char *path) {
    size_t len = 0;
    unsigned char *file = read_file(path, &len);
    gltf_t *g;
    if (!file) die("cannot read %s: %s", path, strerror(errno));
    g = xcalloc(1, sizeof(gltf_t));
    g->path = xstrdup(path);
    g->bmin = v3(1e9f, 1e9f, 1e9f); g->bmax = v3(-1e9f, -1e9f, -1e9f);
    if (len >= 12 && memcmp(file, "glTF", 4) == 0) {
        uint32_t json_len, bin_off = 0;
        memcpy(&json_len, file + 12, 4);
        if (json_len > len - 20) die("bad GLB json chunk");
        g->json = json_parse((char *)file + 20, json_len);
        { size_t p = 20 + (size_t)json_len;
          if (p + 8 <= len) {
              uint32_t clen;
              memcpy(&clen, file + p, 4);
              bin_off = (uint32_t)p + 8;
              g->glb = file + bin_off;
              g->glb_len = len - bin_off;
          }
        }
    } else {
        g->json = json_parse((char *)file, len);
        g->glb = 0; g->glb_len = 0;
    }
    g->filebuf = file;
    gltf_parse_nodes(g);
    gltf_parse_skins(g);
    gltf_parse_meshes(g);
    gltf_parse_materials(g);
    vrm_parse(g);
    gltf_init_morph(g);
    return g;
}


#ifdef TESTHARNESS
int main(int argc, char **argv) {
    gltf_t *g;
    pose_t p;
    int i, j;
    if (argc < 2) { printf("usage: %s model.vrm\n", argv[0]); return 2; }
    g = gltf_load(argv[1]);
    printf("title=%s vrm=%d nodes=%d meshes=%d mats=%d skins=%d morphs=%d\n",
           g->vrm.title, g->vrm.version, g->node_count, g->mesh_count,
           g->material_count, g->skin_count, g->morph_total);
    printf("head node=%d hips=%d leftEye=%d\n", g->vrm.bone_node[HB_HEAD],
           g->vrm.bone_node[HB_HIPS], g->vrm.bone_node[HB_LEFTEYE]);
    for (i = 0; i < EX_COUNT; i++) if (g->vrm.expr[i].nbinds > 0)
        printf("  expr %-10s binds=%d\n", ex_names0[i], g->vrm.expr[i].nbinds);
    pose_reset(&p);
    gltf_apply_pose(g, &p);
    gltf_collect_weights(g, &p);
    gltf_skin_all(g);
    printf("bounds min=(%.3f %.3f %.3f) max=(%.3f %.3f %.3f)\n",
           g->bmin.x, g->bmin.y, g->bmin.z, g->bmax.x, g->bmax.y, g->bmax.z);
    for (i = 0; i < g->mesh_count; i++) {
        printf("mesh %d %s prims=%d targets=%d\n", i, g->meshes[i].name,
               g->meshes[i].nprims, g->meshes[i].ntarget_global);
        for (j = 0; j < g->meshes[i].nprims; j++) {
            prim_t *pr = &g->meshes[i].prims[j];
            printf("   prim %d mat=%d v=%d i=%d targets=%d\n", j, pr->material,
                   pr->vcount, pr->icount, pr->ntarget);
        }
    }
    return 0;
}
#endif

/* ==========================================================================
 * 9. V4L2 webcam capture (memory-mapped buffers) and luma conversion
 * ========================================================================== */
typedef struct {
    int fd;
    int width, height;
    int pixfmt;
    int nbuf;
    void *mem[8];
    size_t len[8];
    unsigned char *gray;   /* width*height */
    unsigned char *rgb;    /* width*height*3 */
    int have_frame;
    unsigned int tex;
    char dev[256];
} cam_t;

static int xioctl(int fd, unsigned long req, void *arg) {
    int r;
    do { r = ioctl(fd, req, arg); } while (r == -1 && errno == EINTR);
    return r;
}

static int cam_open(cam_t *c, const char *dev, int want_w, int want_h) {
    struct v4l2_capability cap;
    struct v4l2_format fmt;
    struct v4l2_requestbuffers req;
    int i;
    memset(c, 0, sizeof(*c));
    c->fd = open(dev, O_RDWR | O_NONBLOCK, 0);
    if (c->fd < 0) { msg("camera: cannot open %s: %s", dev, strerror(errno)); return -1; }
    if (!(xioctl(c->fd, VIDIOC_QUERYCAP, &cap) == 0)) { close(c->fd); c->fd = -1; return -1; }
    if (!(cap.capabilities & V4L2_CAP_VIDEO_CAPTURE)) { close(c->fd); c->fd = -1; return -1; }
    if (!(cap.capabilities & V4L2_CAP_STREAMING)) { msg("camera: %s does not support streaming", dev); close(c->fd); c->fd = -1; return -1; }
    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = (unsigned)want_w;
    fmt.fmt.pix.height = (unsigned)want_h;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
    fmt.fmt.pix.field = V4L2_FIELD_NONE;
    if (xioctl(c->fd, VIDIOC_S_FMT, &fmt) < 0) {
        fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
        if (xioctl(c->fd, VIDIOC_S_FMT, &fmt) < 0) {
            msg("camera: cannot set format: %s", strerror(errno));
            close(c->fd); c->fd = -1; return -1;
        }
    }
    c->width = (int)fmt.fmt.pix.width;
    c->height = (int)fmt.fmt.pix.height;
    c->pixfmt = (int)fmt.fmt.pix.pixelformat;
    msg("camera: %s %dx%d fourcc=%c%c%c%c", dev, c->width, c->height,
        (c->pixfmt) & 0xFF, (c->pixfmt >> 8) & 0xFF, (c->pixfmt >> 16) & 0xFF, (c->pixfmt >> 24) & 0xFF);
    sprintf(c->dev, "%s", dev);
    memset(&req, 0, sizeof(req));
    req.count = 4;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(c->fd, VIDIOC_REQBUFS, &req) < 0) {
        msg("camera: REQBUFS failed: %s", strerror(errno));
        close(c->fd); c->fd = -1; return -1;
    }
    c->nbuf = (int)req.count;
    if (c->nbuf > 8) c->nbuf = 8;
    for (i = 0; i < c->nbuf; i++) {
        struct v4l2_buffer buf;
        memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = (unsigned)i;
        if (xioctl(c->fd, VIDIOC_QUERYBUF, &buf) < 0) return -1;
        c->len[i] = buf.length;
        c->mem[i] = mmap(0, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, c->fd, buf.m.offset);
        if (c->mem[i] == MAP_FAILED) return -1;
    }
    for (i = 0; i < c->nbuf; i++) {
        struct v4l2_buffer buf;
        memset(&buf, 0, sizeof(buf));
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = (unsigned)i;
        if (xioctl(c->fd, VIDIOC_QBUF, &buf) < 0) return -1;
    }
    { enum v4l2_buf_type t = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      if (xioctl(c->fd, VIDIOC_STREAMON, &t) < 0) { msg("camera: STREAMON failed"); return -1; } }
    c->gray = xcalloc((size_t)c->width * (size_t)c->height + 8, 1);
    c->rgb = xcalloc((size_t)c->width * (size_t)c->height * 3 + 8, 1);
    return 0;
}

static void cam_close(cam_t *c) {
    int i;
    if (c->fd >= 0) {
        enum v4l2_buf_type t = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        xioctl(c->fd, VIDIOC_STREAMOFF, &t);
        for (i = 0; i < c->nbuf; i++) if (c->mem[i] && c->mem[i] != MAP_FAILED) munmap(c->mem[i], c->len[i]);
        close(c->fd);
        c->fd = -1;
    }
    free(c->gray); free(c->rgb); c->gray = 0; c->rgb = 0;
}

static void yuyv_to_gray_rgb(const unsigned char *src, int w, int h, unsigned char *gray, unsigned char *rgb) {
    int n = w * h, i, x, y;
    for (i = 0; i < n; i += 2) {
        int y0 = src[i * 2], u = src[i * 2 + 1], y1 = src[i * 2 + 2], v = src[i * 2 + 3];
        int c0 = y0 - 16, c1 = y1 - 16, d = u - 128, e = v - 128;
        gray[i] = (unsigned char)(y0 > 255 ? 255 : (y0 < 0 ? 0 : y0));
        if (i + 1 < n) gray[i + 1] = (unsigned char)(y1 > 255 ? 255 : (y1 < 0 ? 0 : y1));
        rgb[i * 3 + 0] = (unsigned char)clampf((float)((298 * c0 + 409 * e + 128) >> 8), 0, 255);
        rgb[i * 3 + 1] = (unsigned char)clampf((float)((298 * c0 - 100 * d - 208 * e + 128) >> 8), 0, 255);
        rgb[i * 3 + 2] = (unsigned char)clampf((float)((298 * c0 + 516 * d + 128) >> 8), 0, 255);
        if (i + 1 < n) {
            rgb[(i + 1) * 3 + 0] = (unsigned char)clampf((float)((298 * c1 + 409 * e + 128) >> 8), 0, 255);
            rgb[(i + 1) * 3 + 1] = (unsigned char)clampf((float)((298 * c1 - 100 * d - 208 * e + 128) >> 8), 0, 255);
            rgb[(i + 1) * 3 + 2] = (unsigned char)clampf((float)((298 * c1 + 516 * d + 128) >> 8), 0, 255);
        }
    }
    (void)x; (void)y;
}

static void gray_from_rgb(const unsigned char *rgb, int n, unsigned char *gray) {
    int i;
    for (i = 0; i < n; i++) gray[i] = (unsigned char)((rgb[i * 3] * 77 + rgb[i * 3 + 1] * 150 + rgb[i * 3 + 2] * 29) >> 8);
}

static int cam_grab(cam_t *c, int w, int h) {
    struct v4l2_buffer buf;
    fd_set fds;
    struct timeval tv;
    int r;
    if (c->fd < 0) return -1;
    FD_ZERO(&fds); FD_SET(c->fd, &fds);
    tv.tv_sec = 0; tv.tv_usec = 15000;
    r = select(c->fd + 1, &fds, 0, 0, &tv);
    if (r <= 0) return -1;
    memset(&buf, 0, sizeof(buf));
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;
    if (xioctl(c->fd, VIDIOC_DQBUF, &buf) < 0) return -1;
    if (c->pixfmt == V4L2_PIX_FMT_YUYV) {
        yuyv_to_gray_rgb((const unsigned char *)c->mem[buf.index], c->width, c->height, c->gray, c->rgb);
    } else if (c->pixfmt == V4L2_PIX_FMT_MJPEG) {
        image_t *im = image_decode((const unsigned char *)c->mem[buf.index], buf.bytesused);
        if (im) {
            int n = w * h, y, x;
            for (y = 0; y < h; y++) for (x = 0; x < w; x++) {
                int sx = x * im->w / w, sy = y * im->h / h;
                int o = (sy * im->w + sx) * im->comp;
                c->rgb[(y * w + x) * 3 + 0] = im->px[o];
                c->rgb[(y * w + x) * 3 + 1] = im->px[o + 1];
                c->rgb[(y * w + x) * 3 + 2] = im->px[o + 2];
            }
            gray_from_rgb(c->rgb, n, c->gray);
            free(im->px); free(im);
        }
    }
    xioctl(c->fd, VIDIOC_QBUF, &buf);
    c->have_frame = 1;
    return 0;
}

/* upload the last captured frame into an RGB texture (dimensions must match) */
static void cam_upload(cam_t *c, int w, int h) {
    if (c->have_frame == 0) return;
    if (c->tex == 0) glGenTextures(1, &c->tex);
    glBindTexture(GL_TEXTURE_2D, c->tex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, w, h, 0, GL_RGB, GL_UNSIGNED_BYTE, c->rgb);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);
}

/*
 * ---------------------------------------------------------------------------
 * Build
 * ---------------------------------------------------------------------------
 *
 *   gcc -O2 -o vrmv4l vrmv4l.c -lGL -lX11 -lm
 *
 * or with g++ (the source is valid C++ as well):
 *
 *   g++ -O2 -o vrmv4l vrmv4l.cpp -lGL -lX11 -lm
 *
 * The source is plain C99/C++ (no C++ features are used).  Compile it either
 * as C or as C++; the .c or .cpp suffix only picks the default language.
 *
 * Requirements: OpenGL 3.3 core (GLX), Xlib and libm.  PNG/JPEG decoding
 * and the basic-Latin HUD font are included directly in this file.
 *
 * Run
 * ---
 *   ./vrmv4l --help
 *   ./vrmv4l --model model/bha2r.vrm
 *   ./vrmv4l --model model/quu.vrm --camera /dev/video0
 *
 * Dragging with the left mouse button orbits the avatar around its head,
 * the mouse wheel zooms.  Keys: H toggles the HUD, T toggles the tracking
 * overlay, C toggles the camera preview, R resets the view, Q or ESC quits.
 * ---------------------------------------------------------------------------
 */

/* ==========================================================================
 * 10. lightweight face tracking
 *
 * The tracker uses an embedded 24x24 Haar cascade for face localization,
 * bounded image-space eye/mouth measurements, and Kalidoface/Kalidokit-style
 * normalized ratios for blinking, mouth shapes and relative head motion.
 * All classifier data is compiled into this file: no OpenCV, model download,
 * XML file, network service or external runtime is required.
 *
 *   face box            : 25-stage frontal-face Haar cascade
 *   blinkLeft/Right     : eye aspect ratio / 0.285, remapped and smoothed
 *   aa,ih,ou,ee,oh     : mouth height/width ratios and Kalidokit eF shapes
 *   head pitch/yaw/roll: neutral eye/mouth geometry and eye-line tilt
 *
 * Detection runs at most 192x144 pixels and all feature searches are bounded
 * by the current face box, keeping both CPU cost and landmark jumps limited.
 * ========================================================================== */
typedef struct {
    float cx, cy;          /* face center, normalised 0..1 */
    float w, h;            /* face size, normalised */
    float eye[2][2];       /* eye centers in normalised coords */
    float mouth[2];
    int eyes_found;
    int mouth_found;
    float eye_score[2];    /* 0 = open, 1 = closed */
    float mouth_open;      /* mouth opening / inter-eye distance */
    float mouth_wide;      /* mouth width / inter-eye distance */
    float yaw, pitch, roll;
    float brow_raise;      /* 0..1 */
    float neutral_mouth_x, neutral_mouth_y;
    int neutral_frames;
    int lost;
    int confirm;
    int prior;
    float thr;
    float eye_open[2];
    float mouth_h;
    float mouth_w;
} track_t;

static void track_init(track_t *t) {
    memset(t, 0, sizeof(*t));
    t->cx = 0.5f; t->cy = 0.5f; t->w = 0.42f; t->h = 0.52f;
    t->eye[0][0] = 0.40f; t->eye[0][1] = 0.42f;
    t->eye[1][0] = 0.60f; t->eye[1][1] = 0.42f;
    t->mouth[0] = 0.50f; t->mouth[1] = 0.62f;
}

/* connected components on a binary map */



/* segment dark facial features inside the face box and update the tracker */
/* mean luma over a rectangle clamped to the image */




/* move a tracked point towards a target under a hard per-update step limit;
 * a wrong detection can therefore never teleport a feature across the face */

/*
 * Segment the darker facial features inside the face box and update the
 * tracker.  Feature positions are predicted, then only candidate blobs close
 * to the prediction are accepted, and every update is step limited.  The
 * expression measurements are sampled around the *tracked* positions, so
 * lighting changes or stray blobs can never make the eyes or mouth fly away.
 */
static float track_smooth(float cur, float target, float rate, float dt);

typedef struct { short x, y, w, h; float weight; } haar_rect_t;
typedef struct { int first, n; } haar_feature_t;
typedef struct { int feature; float threshold, left, right; } haar_node_t;
typedef struct { int first, n; float threshold; } haar_stage_t;
typedef struct { int x, y, size; float score; } haar_box_t;

/* The frontal-face cascade is derived from OpenCV's
 * haarcascade_frontalface_default.xml (24x24, 25 stages).  The classifier
 * data and evaluator are embedded; OpenCV is not required at build or run time.
 *
 * Copyright (C) 2000, Intel Corporation, all rights reserved.
 * Third party copyrights are property of their respective owners.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *   * Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *   * The name of Intel Corporation may not be used to endorse or promote
 *     products derived from this software without specific prior written
 *     permission.
 *
 * This software is provided by the copyright holders and contributors "as is"
 * and any express or implied warranties, including, but not limited to, the
 * implied warranties of merchantability and fitness for a particular purpose
 * are disclaimed.  In no event shall the Intel Corporation or contributors be
 * liable for any direct, indirect, incidental, special, exemplary, or
 * consequential damages (including, but not limited to, procurement of
 * substitute goods or services; loss of use, data, or profits; or business
 * interruption) however caused and on any theory of liability, whether in
 * contract, strict liability, or tort (including negligence or otherwise)
 * arising in any way out of the use of this software, even if advised of the
 * possibility of such damage.
 */
static const haar_rect_t haar_rects[] = {
    {6,4,12,9,-1.000000000e+00f},
    {6,7,12,3,3.000000000e+00f},
    {6,4,12,7,-1.000000000e+00f},
    {10,4,4,7,3.000000000e+00f},
    {3,9,18,9,-1.000000000e+00f},
    {3,12,18,3,3.000000000e+00f},
    {8,18,9,6,-1.000000000e+00f},
    {8,20,9,2,3.000000000e+00f},
    {3,5,4,19,-1.000000000e+00f},
    {5,5,2,19,2.000000000e+00f},
    {6,5,12,16,-1.000000000e+00f},
    {6,13,12,8,2.000000000e+00f},
    {5,8,12,6,-1.000000000e+00f},
    {5,11,12,3,2.000000000e+00f},
    {11,14,4,10,-1.000000000e+00f},
    {11,19,4,5,2.000000000e+00f},
    {4,0,7,6,-1.000000000e+00f},
    {4,3,7,3,2.000000000e+00f},
    {6,6,12,6,-1.000000000e+00f},
    {6,8,12,2,3.000000000e+00f},
    {6,4,12,7,-1.000000000e+00f},
    {10,4,4,7,3.000000000e+00f},
    {1,8,19,12,-1.000000000e+00f},
    {1,12,19,4,3.000000000e+00f},
    {0,2,24,3,-1.000000000e+00f},
    {8,2,8,3,3.000000000e+00f},
    {9,9,6,15,-1.000000000e+00f},
    {9,14,6,5,3.000000000e+00f},
    {5,6,14,10,-1.000000000e+00f},
    {5,11,14,5,2.000000000e+00f},
    {5,0,14,9,-1.000000000e+00f},
    {5,3,14,3,3.000000000e+00f},
    {13,11,9,6,-1.000000000e+00f},
    {16,11,3,6,3.000000000e+00f},
    {7,5,6,10,-1.000000000e+00f},
    {9,5,2,10,3.000000000e+00f},
    {10,8,6,10,-1.000000000e+00f},
    {12,8,2,10,3.000000000e+00f},
    {2,5,4,9,-1.000000000e+00f},
    {4,5,2,9,2.000000000e+00f},
    {18,0,6,11,-1.000000000e+00f},
    {20,0,2,11,3.000000000e+00f},
    {0,6,24,13,-1.000000000e+00f},
    {8,6,8,13,3.000000000e+00f},
    {9,6,6,9,-1.000000000e+00f},
    {11,6,2,9,3.000000000e+00f},
    {7,18,10,6,-1.000000000e+00f},
    {7,20,10,2,3.000000000e+00f},
    {5,7,14,12,-1.000000000e+00f},
    {5,13,14,6,2.000000000e+00f},
    {0,3,24,3,-1.000000000e+00f},
    {8,3,8,3,3.000000000e+00f},
    {5,8,15,6,-1.000000000e+00f},
    {5,11,15,3,2.000000000e+00f},
    {9,6,5,14,-1.000000000e+00f},
    {9,13,5,7,2.000000000e+00f},
    {9,5,6,10,-1.000000000e+00f},
    {11,5,2,10,3.000000000e+00f},
    {6,6,3,12,-1.000000000e+00f},
    {6,12,3,6,2.000000000e+00f},
    {3,21,18,3,-1.000000000e+00f},
    {9,21,6,3,3.000000000e+00f},
    {5,6,13,6,-1.000000000e+00f},
    {5,8,13,2,3.000000000e+00f},
    {18,1,6,15,-1.000000000e+00f},
    {18,1,3,15,2.000000000e+00f},
    {1,1,6,15,-1.000000000e+00f},
    {4,1,3,15,2.000000000e+00f},
    {0,8,24,15,-1.000000000e+00f},
    {8,8,8,15,3.000000000e+00f},
    {5,6,14,12,-1.000000000e+00f},
    {5,6,7,6,2.000000000e+00f},
    {12,12,7,6,2.000000000e+00f},
    {2,12,21,12,-1.000000000e+00f},
    {2,16,21,4,3.000000000e+00f},
    {8,1,4,10,-1.000000000e+00f},
    {10,1,2,10,2.000000000e+00f},
    {2,13,20,10,-1.000000000e+00f},
    {2,13,10,10,2.000000000e+00f},
    {0,1,6,13,-1.000000000e+00f},
    {2,1,2,13,3.000000000e+00f},
    {20,2,4,13,-1.000000000e+00f},
    {20,2,2,13,2.000000000e+00f},
    {0,5,22,19,-1.000000000e+00f},
    {11,5,11,19,2.000000000e+00f},
    {18,4,6,9,-1.000000000e+00f},
    {20,4,2,9,3.000000000e+00f},
    {0,3,6,11,-1.000000000e+00f},
    {2,3,2,11,3.000000000e+00f},
    {12,1,4,9,-1.000000000e+00f},
    {12,1,2,9,2.000000000e+00f},
    {0,6,19,3,-1.000000000e+00f},
    {0,7,19,1,3.000000000e+00f},
    {12,1,4,9,-1.000000000e+00f},
    {12,1,2,9,2.000000000e+00f},
    {8,1,4,9,-1.000000000e+00f},
    {10,1,2,9,2.000000000e+00f},
    {5,5,14,14,-1.000000000e+00f},
    {12,5,7,7,2.000000000e+00f},
    {5,12,7,7,2.000000000e+00f},
    {1,10,18,2,-1.000000000e+00f},
    {1,11,18,1,2.000000000e+00f},
    {17,13,4,11,-1.000000000e+00f},
    {17,13,2,11,2.000000000e+00f},
    {0,4,6,9,-1.000000000e+00f},
    {0,7,6,3,3.000000000e+00f},
    {6,4,12,9,-1.000000000e+00f},
    {6,7,12,3,3.000000000e+00f},
    {6,5,12,6,-1.000000000e+00f},
    {10,5,4,6,3.000000000e+00f},
    {0,1,24,5,-1.000000000e+00f},
    {8,1,8,5,3.000000000e+00f},
    {4,10,18,6,-1.000000000e+00f},
    {4,12,18,2,3.000000000e+00f},
    {2,17,12,6,-1.000000000e+00f},
    {2,17,6,3,2.000000000e+00f},
    {8,20,6,3,2.000000000e+00f},
    {19,3,4,13,-1.000000000e+00f},
    {19,3,2,13,2.000000000e+00f},
    {1,3,4,13,-1.000000000e+00f},
    {3,3,2,13,2.000000000e+00f},
    {0,1,24,23,-1.000000000e+00f},
    {8,1,8,23,3.000000000e+00f},
    {1,7,8,12,-1.000000000e+00f},
    {1,11,8,4,3.000000000e+00f},
    {14,7,3,14,-1.000000000e+00f},
    {14,14,3,7,2.000000000e+00f},
    {3,12,16,6,-1.000000000e+00f},
    {3,12,8,3,2.000000000e+00f},
    {11,15,8,3,2.000000000e+00f},
    {6,6,12,6,-1.000000000e+00f},
    {6,8,12,2,3.000000000e+00f},
    {8,7,6,12,-1.000000000e+00f},
    {8,13,6,6,2.000000000e+00f},
    {15,15,9,6,-1.000000000e+00f},
    {15,17,9,2,3.000000000e+00f},
    {1,17,18,3,-1.000000000e+00f},
    {1,18,18,1,3.000000000e+00f},
    {4,4,16,12,-1.000000000e+00f},
    {4,10,16,6,2.000000000e+00f},
    {0,1,4,20,-1.000000000e+00f},
    {2,1,2,20,2.000000000e+00f},
    {3,0,18,2,-1.000000000e+00f},
    {3,1,18,1,2.000000000e+00f},
    {1,5,20,14,-1.000000000e+00f},
    {1,5,10,7,2.000000000e+00f},
    {11,12,10,7,2.000000000e+00f},
    {5,8,14,12,-1.000000000e+00f},
    {5,12,14,4,3.000000000e+00f},
    {3,14,7,9,-1.000000000e+00f},
    {3,17,7,3,3.000000000e+00f},
    {14,15,9,6,-1.000000000e+00f},
    {14,17,9,2,3.000000000e+00f},
    {1,15,9,6,-1.000000000e+00f},
    {1,17,9,2,3.000000000e+00f},
    {11,6,8,10,-1.000000000e+00f},
    {15,6,4,5,2.000000000e+00f},
    {11,11,4,5,2.000000000e+00f},
    {5,5,14,14,-1.000000000e+00f},
    {5,5,7,7,2.000000000e+00f},
    {12,12,7,7,2.000000000e+00f},
    {6,0,12,5,-1.000000000e+00f},
    {10,0,4,5,3.000000000e+00f},
    {9,0,6,9,-1.000000000e+00f},
    {9,3,6,3,3.000000000e+00f},
    {9,6,6,9,-1.000000000e+00f},
    {11,6,2,9,3.000000000e+00f},
    {7,0,6,9,-1.000000000e+00f},
    {9,0,2,9,3.000000000e+00f},
    {10,6,6,9,-1.000000000e+00f},
    {12,6,2,9,3.000000000e+00f},
    {8,6,6,9,-1.000000000e+00f},
    {10,6,2,9,3.000000000e+00f},
    {3,8,18,4,-1.000000000e+00f},
    {9,8,6,4,3.000000000e+00f},
    {6,0,12,9,-1.000000000e+00f},
    {6,3,12,3,3.000000000e+00f},
    {0,0,24,6,-1.000000000e+00f},
    {8,0,8,6,3.000000000e+00f},
    {4,7,16,12,-1.000000000e+00f},
    {4,11,16,4,3.000000000e+00f},
    {11,6,6,6,-1.000000000e+00f},
    {11,6,3,6,2.000000000e+00f},
    {0,20,24,3,-1.000000000e+00f},
    {8,20,8,3,3.000000000e+00f},
    {11,6,4,9,-1.000000000e+00f},
    {11,6,2,9,2.000000000e+00f},
    {4,13,15,4,-1.000000000e+00f},
    {9,13,5,4,3.000000000e+00f},
    {11,6,4,9,-1.000000000e+00f},
    {11,6,2,9,2.000000000e+00f},
    {9,6,4,9,-1.000000000e+00f},
    {11,6,2,9,2.000000000e+00f},
    {9,12,6,12,-1.000000000e+00f},
    {9,18,6,6,2.000000000e+00f},
    {1,22,18,2,-1.000000000e+00f},
    {1,23,18,1,2.000000000e+00f},
    {10,7,4,10,-1.000000000e+00f},
    {10,12,4,5,2.000000000e+00f},
    {6,7,8,10,-1.000000000e+00f},
    {6,12,8,5,2.000000000e+00f},
    {7,6,10,6,-1.000000000e+00f},
    {7,8,10,2,3.000000000e+00f},
    {0,14,10,4,-1.000000000e+00f},
    {0,16,10,2,2.000000000e+00f},
    {6,18,18,2,-1.000000000e+00f},
    {6,19,18,1,2.000000000e+00f},
    {1,1,22,3,-1.000000000e+00f},
    {1,2,22,1,3.000000000e+00f},
    {6,16,18,3,-1.000000000e+00f},
    {6,17,18,1,3.000000000e+00f},
    {2,4,6,15,-1.000000000e+00f},
    {5,4,3,15,2.000000000e+00f},
    {20,4,4,10,-1.000000000e+00f},
    {20,4,2,10,2.000000000e+00f},
    {0,4,4,10,-1.000000000e+00f},
    {2,4,2,10,2.000000000e+00f},
    {2,16,20,6,-1.000000000e+00f},
    {12,16,10,3,2.000000000e+00f},
    {2,19,10,3,2.000000000e+00f},
    {0,12,8,9,-1.000000000e+00f},
    {4,12,4,9,2.000000000e+00f},
    {12,0,6,9,-1.000000000e+00f},
    {14,0,2,9,3.000000000e+00f},
    {5,10,6,6,-1.000000000e+00f},
    {8,10,3,6,2.000000000e+00f},
    {11,8,12,6,-1.000000000e+00f},
    {17,8,6,3,2.000000000e+00f},
    {11,11,6,3,2.000000000e+00f},
    {0,8,12,6,-1.000000000e+00f},
    {0,8,6,3,2.000000000e+00f},
    {6,11,6,3,2.000000000e+00f},
    {12,0,6,9,-1.000000000e+00f},
    {14,0,2,9,3.000000000e+00f},
    {6,0,6,9,-1.000000000e+00f},
    {8,0,2,9,3.000000000e+00f},
    {8,14,9,6,-1.000000000e+00f},
    {8,16,9,2,3.000000000e+00f},
    {0,16,9,6,-1.000000000e+00f},
    {0,18,9,2,3.000000000e+00f},
    {10,8,6,10,-1.000000000e+00f},
    {12,8,2,10,3.000000000e+00f},
    {3,19,12,3,-1.000000000e+00f},
    {9,19,6,3,2.000000000e+00f},
    {2,10,20,2,-1.000000000e+00f},
    {2,11,20,1,2.000000000e+00f},
    {2,9,18,12,-1.000000000e+00f},
    {2,9,9,6,2.000000000e+00f},
    {11,15,9,6,2.000000000e+00f},
    {3,0,18,24,-1.000000000e+00f},
    {3,0,9,24,2.000000000e+00f},
    {5,6,14,10,-1.000000000e+00f},
    {5,6,7,5,2.000000000e+00f},
    {12,11,7,5,2.000000000e+00f},
    {9,5,10,12,-1.000000000e+00f},
    {14,5,5,6,2.000000000e+00f},
    {9,11,5,6,2.000000000e+00f},
    {4,5,12,12,-1.000000000e+00f},
    {4,5,6,6,2.000000000e+00f},
    {10,11,6,6,2.000000000e+00f},
    {4,14,18,3,-1.000000000e+00f},
    {4,15,18,1,3.000000000e+00f},
    {6,13,8,8,-1.000000000e+00f},
    {6,17,8,4,2.000000000e+00f},
    {3,16,18,6,-1.000000000e+00f},
    {3,19,18,3,2.000000000e+00f},
    {0,0,6,6,-1.000000000e+00f},
    {3,0,3,6,2.000000000e+00f},
    {6,6,12,18,-1.000000000e+00f},
    {10,6,4,18,3.000000000e+00f},
    {6,1,4,14,-1.000000000e+00f},
    {8,1,2,14,2.000000000e+00f},
    {3,2,19,2,-1.000000000e+00f},
    {3,3,19,1,2.000000000e+00f},
    {1,8,22,13,-1.000000000e+00f},
    {12,8,11,13,2.000000000e+00f},
    {8,9,11,4,-1.000000000e+00f},
    {8,11,11,2,2.000000000e+00f},
    {0,12,15,10,-1.000000000e+00f},
    {5,12,5,10,3.000000000e+00f},
    {12,16,12,6,-1.000000000e+00f},
    {16,16,4,6,3.000000000e+00f},
    {0,16,12,6,-1.000000000e+00f},
    {4,16,4,6,3.000000000e+00f},
    {19,1,5,12,-1.000000000e+00f},
    {19,5,5,4,3.000000000e+00f},
    {0,2,24,4,-1.000000000e+00f},
    {8,2,8,4,3.000000000e+00f},
    {6,8,12,4,-1.000000000e+00f},
    {6,10,12,2,2.000000000e+00f},
    {7,5,9,6,-1.000000000e+00f},
    {10,5,3,6,3.000000000e+00f},
    {9,17,6,6,-1.000000000e+00f},
    {9,20,6,3,2.000000000e+00f},
    {0,7,22,15,-1.000000000e+00f},
    {0,12,22,5,3.000000000e+00f},
    {4,1,17,9,-1.000000000e+00f},
    {4,4,17,3,3.000000000e+00f},
    {7,5,6,10,-1.000000000e+00f},
    {9,5,2,10,3.000000000e+00f},
    {18,1,6,8,-1.000000000e+00f},
    {18,1,3,8,2.000000000e+00f},
    {0,1,6,7,-1.000000000e+00f},
    {3,1,3,7,2.000000000e+00f},
    {18,0,6,22,-1.000000000e+00f},
    {18,0,3,22,2.000000000e+00f},
    {0,0,6,22,-1.000000000e+00f},
    {3,0,3,22,2.000000000e+00f},
    {16,7,8,16,-1.000000000e+00f},
    {16,7,4,16,2.000000000e+00f},
    {2,10,19,6,-1.000000000e+00f},
    {2,12,19,2,3.000000000e+00f},
    {9,9,6,12,-1.000000000e+00f},
    {9,13,6,4,3.000000000e+00f},
    {2,15,17,6,-1.000000000e+00f},
    {2,17,17,2,3.000000000e+00f},
    {14,7,3,14,-1.000000000e+00f},
    {14,14,3,7,2.000000000e+00f},
    {5,6,8,10,-1.000000000e+00f},
    {5,6,4,5,2.000000000e+00f},
    {9,11,4,5,2.000000000e+00f},
    {15,8,9,11,-1.000000000e+00f},
    {18,8,3,11,3.000000000e+00f},
    {0,8,9,11,-1.000000000e+00f},
    {3,8,3,11,3.000000000e+00f},
    {8,6,10,18,-1.000000000e+00f},
    {8,15,10,9,2.000000000e+00f},
    {7,7,3,14,-1.000000000e+00f},
    {7,14,3,7,2.000000000e+00f},
    {0,14,24,8,-1.000000000e+00f},
    {8,14,8,8,3.000000000e+00f},
    {1,10,18,14,-1.000000000e+00f},
    {10,10,9,14,2.000000000e+00f},
    {14,12,6,6,-1.000000000e+00f},
    {14,15,6,3,2.000000000e+00f},
    {7,0,10,16,-1.000000000e+00f},
    {7,0,5,8,2.000000000e+00f},
    {12,8,5,8,2.000000000e+00f},
    {10,0,9,6,-1.000000000e+00f},
    {13,0,3,6,3.000000000e+00f},
    {4,3,16,4,-1.000000000e+00f},
    {12,3,8,4,2.000000000e+00f},
    {10,0,9,6,-1.000000000e+00f},
    {13,0,3,6,3.000000000e+00f},
    {1,1,20,4,-1.000000000e+00f},
    {1,1,10,2,2.000000000e+00f},
    {11,3,10,2,2.000000000e+00f},
    {10,0,9,6,-1.000000000e+00f},
    {13,0,3,6,3.000000000e+00f},
    {5,0,9,6,-1.000000000e+00f},
    {8,0,3,6,3.000000000e+00f},
    {8,18,10,6,-1.000000000e+00f},
    {8,20,10,2,3.000000000e+00f},
    {6,3,6,9,-1.000000000e+00f},
    {8,3,2,9,3.000000000e+00f},
    {7,3,12,6,-1.000000000e+00f},
    {7,5,12,2,3.000000000e+00f},
    {0,10,18,3,-1.000000000e+00f},
    {0,11,18,1,3.000000000e+00f},
    {1,10,22,3,-1.000000000e+00f},
    {1,11,22,1,3.000000000e+00f},
    {5,11,8,8,-1.000000000e+00f},
    {9,11,4,8,2.000000000e+00f},
    {12,11,6,6,-1.000000000e+00f},
    {12,11,3,6,2.000000000e+00f},
    {6,11,6,6,-1.000000000e+00f},
    {9,11,3,6,2.000000000e+00f},
    {7,10,11,6,-1.000000000e+00f},
    {7,12,11,2,3.000000000e+00f},
    {0,13,24,4,-1.000000000e+00f},
    {0,13,12,2,2.000000000e+00f},
    {12,15,12,2,2.000000000e+00f},
    {2,4,22,12,-1.000000000e+00f},
    {13,4,11,6,2.000000000e+00f},
    {2,10,11,6,2.000000000e+00f},
    {2,0,20,17,-1.000000000e+00f},
    {12,0,10,17,2.000000000e+00f},
    {14,0,2,24,-1.000000000e+00f},
    {14,0,1,24,2.000000000e+00f},
    {8,0,2,24,-1.000000000e+00f},
    {9,0,1,24,2.000000000e+00f},
    {14,1,2,22,-1.000000000e+00f},
    {14,1,1,22,2.000000000e+00f},
    {8,1,2,22,-1.000000000e+00f},
    {9,1,1,22,2.000000000e+00f},
    {17,6,3,18,-1.000000000e+00f},
    {18,6,1,18,3.000000000e+00f},
    {6,14,9,6,-1.000000000e+00f},
    {6,16,9,2,3.000000000e+00f},
    {13,14,9,4,-1.000000000e+00f},
    {13,16,9,2,2.000000000e+00f},
    {3,18,18,3,-1.000000000e+00f},
    {3,19,18,1,3.000000000e+00f},
    {9,4,8,18,-1.000000000e+00f},
    {13,4,4,9,2.000000000e+00f},
    {9,13,4,9,2.000000000e+00f},
    {0,17,18,3,-1.000000000e+00f},
    {0,18,18,1,3.000000000e+00f},
    {0,2,12,4,-1.000000000e+00f},
    {6,2,6,4,2.000000000e+00f},
    {6,8,14,6,-1.000000000e+00f},
    {6,11,14,3,2.000000000e+00f},
    {7,5,6,6,-1.000000000e+00f},
    {10,5,3,6,2.000000000e+00f},
    {10,5,6,16,-1.000000000e+00f},
    {10,13,6,8,2.000000000e+00f},
    {1,4,9,16,-1.000000000e+00f},
    {4,4,3,16,3.000000000e+00f},
    {5,0,18,9,-1.000000000e+00f},
    {5,3,18,3,3.000000000e+00f},
    {9,15,5,8,-1.000000000e+00f},
    {9,19,5,4,2.000000000e+00f},
    {20,0,4,9,-1.000000000e+00f},
    {20,0,2,9,2.000000000e+00f},
    {2,0,18,3,-1.000000000e+00f},
    {2,1,18,1,3.000000000e+00f},
    {5,22,19,2,-1.000000000e+00f},
    {5,23,19,1,2.000000000e+00f},
    {0,0,4,9,-1.000000000e+00f},
    {2,0,2,9,2.000000000e+00f},
    {5,6,19,18,-1.000000000e+00f},
    {5,12,19,6,3.000000000e+00f},
    {0,1,6,9,-1.000000000e+00f},
    {2,1,2,9,3.000000000e+00f},
    {6,5,14,12,-1.000000000e+00f},
    {13,5,7,6,2.000000000e+00f},
    {6,11,7,6,2.000000000e+00f},
    {0,1,20,2,-1.000000000e+00f},
    {0,2,20,1,2.000000000e+00f},
    {1,2,22,3,-1.000000000e+00f},
    {1,3,22,1,3.000000000e+00f},
    {2,8,7,9,-1.000000000e+00f},
    {2,11,7,3,3.000000000e+00f},
    {2,12,22,4,-1.000000000e+00f},
    {13,12,11,2,2.000000000e+00f},
    {2,14,11,2,2.000000000e+00f},
    {0,12,22,4,-1.000000000e+00f},
    {0,12,11,2,2.000000000e+00f},
    {11,14,11,2,2.000000000e+00f},
    {9,7,6,11,-1.000000000e+00f},
    {11,7,2,11,3.000000000e+00f},
    {7,1,9,6,-1.000000000e+00f},
    {10,1,3,6,3.000000000e+00f},
    {11,2,4,10,-1.000000000e+00f},
    {11,7,4,5,2.000000000e+00f},
    {6,4,12,12,-1.000000000e+00f},
    {6,10,12,6,2.000000000e+00f},
    {18,1,6,15,-1.000000000e+00f},
    {18,6,6,5,3.000000000e+00f},
    {3,15,18,3,-1.000000000e+00f},
    {3,16,18,1,3.000000000e+00f},
    {18,5,6,9,-1.000000000e+00f},
    {18,8,6,3,3.000000000e+00f},
    {1,5,16,6,-1.000000000e+00f},
    {1,5,8,3,2.000000000e+00f},
    {9,8,8,3,2.000000000e+00f},
    {11,0,6,9,-1.000000000e+00f},
    {13,0,2,9,3.000000000e+00f},
    {0,4,24,14,-1.000000000e+00f},
    {0,4,12,7,2.000000000e+00f},
    {12,11,12,7,2.000000000e+00f},
    {13,0,4,13,-1.000000000e+00f},
    {13,0,2,13,2.000000000e+00f},
    {7,0,4,13,-1.000000000e+00f},
    {9,0,2,13,2.000000000e+00f},
    {11,6,6,9,-1.000000000e+00f},
    {13,6,2,9,3.000000000e+00f},
    {8,7,6,9,-1.000000000e+00f},
    {10,7,2,9,3.000000000e+00f},
    {13,17,9,6,-1.000000000e+00f},
    {13,19,9,2,3.000000000e+00f},
    {2,18,14,6,-1.000000000e+00f},
    {2,18,7,3,2.000000000e+00f},
    {9,21,7,3,2.000000000e+00f},
    {3,18,18,4,-1.000000000e+00f},
    {12,18,9,2,2.000000000e+00f},
    {3,20,9,2,2.000000000e+00f},
    {0,20,15,4,-1.000000000e+00f},
    {5,20,5,4,3.000000000e+00f},
    {9,15,15,9,-1.000000000e+00f},
    {14,15,5,9,3.000000000e+00f},
    {4,4,16,4,-1.000000000e+00f},
    {4,6,16,2,2.000000000e+00f},
    {7,6,10,6,-1.000000000e+00f},
    {7,8,10,2,3.000000000e+00f},
    {0,14,15,10,-1.000000000e+00f},
    {5,14,5,10,3.000000000e+00f},
    {7,9,10,14,-1.000000000e+00f},
    {12,9,5,7,2.000000000e+00f},
    {7,16,5,7,2.000000000e+00f},
    {7,6,6,9,-1.000000000e+00f},
    {9,6,2,9,3.000000000e+00f},
    {3,6,18,3,-1.000000000e+00f},
    {3,7,18,1,3.000000000e+00f},
    {0,10,18,3,-1.000000000e+00f},
    {0,11,18,1,3.000000000e+00f},
    {3,16,18,4,-1.000000000e+00f},
    {12,16,9,2,2.000000000e+00f},
    {3,18,9,2,2.000000000e+00f},
    {4,6,14,6,-1.000000000e+00f},
    {4,6,7,3,2.000000000e+00f},
    {11,9,7,3,2.000000000e+00f},
    {13,0,2,18,-1.000000000e+00f},
    {13,0,1,18,2.000000000e+00f},
    {9,0,2,18,-1.000000000e+00f},
    {10,0,1,18,2.000000000e+00f},
    {5,7,15,10,-1.000000000e+00f},
    {10,7,5,10,3.000000000e+00f},
    {1,20,21,4,-1.000000000e+00f},
    {8,20,7,4,3.000000000e+00f},
    {10,5,5,18,-1.000000000e+00f},
    {10,14,5,9,2.000000000e+00f},
    {0,2,24,6,-1.000000000e+00f},
    {0,2,12,3,2.000000000e+00f},
    {12,5,12,3,2.000000000e+00f},
    {1,1,22,8,-1.000000000e+00f},
    {12,1,11,4,2.000000000e+00f},
    {1,5,11,4,2.000000000e+00f},
    {4,0,15,9,-1.000000000e+00f},
    {4,3,15,3,3.000000000e+00f},
    {0,0,24,19,-1.000000000e+00f},
    {8,0,8,19,3.000000000e+00f},
    {2,21,18,3,-1.000000000e+00f},
    {11,21,9,3,2.000000000e+00f},
    {9,7,10,4,-1.000000000e+00f},
    {9,7,5,4,2.000000000e+00f},
    {5,7,10,4,-1.000000000e+00f},
    {10,7,5,4,2.000000000e+00f},
    {17,8,6,16,-1.000000000e+00f},
    {20,8,3,8,2.000000000e+00f},
    {17,16,3,8,2.000000000e+00f},
    {1,15,20,4,-1.000000000e+00f},
    {1,15,10,2,2.000000000e+00f},
    {11,17,10,2,2.000000000e+00f},
    {14,15,10,6,-1.000000000e+00f},
    {14,17,10,2,3.000000000e+00f},
    {3,0,16,9,-1.000000000e+00f},
    {3,3,16,3,3.000000000e+00f},
    {15,6,7,15,-1.000000000e+00f},
    {15,11,7,5,3.000000000e+00f},
    {9,1,6,13,-1.000000000e+00f},
    {11,1,2,13,3.000000000e+00f},
    {17,2,6,14,-1.000000000e+00f},
    {17,2,3,14,2.000000000e+00f},
    {3,14,12,10,-1.000000000e+00f},
    {3,14,6,5,2.000000000e+00f},
    {9,19,6,5,2.000000000e+00f},
    {7,6,10,6,-1.000000000e+00f},
    {7,8,10,2,3.000000000e+00f},
    {1,2,6,14,-1.000000000e+00f},
    {4,2,3,14,2.000000000e+00f},
    {10,4,5,12,-1.000000000e+00f},
    {10,8,5,4,3.000000000e+00f},
    {0,17,24,5,-1.000000000e+00f},
    {8,17,8,5,3.000000000e+00f},
    {15,7,5,12,-1.000000000e+00f},
    {15,11,5,4,3.000000000e+00f},
    {3,1,6,12,-1.000000000e+00f},
    {3,1,3,6,2.000000000e+00f},
    {6,7,3,6,2.000000000e+00f},
    {12,13,6,6,-1.000000000e+00f},
    {12,16,6,3,2.000000000e+00f},
    {6,13,6,6,-1.000000000e+00f},
    {6,16,6,3,2.000000000e+00f},
    {14,6,3,16,-1.000000000e+00f},
    {14,14,3,8,2.000000000e+00f},
    {1,12,13,6,-1.000000000e+00f},
    {1,14,13,2,3.000000000e+00f},
    {13,1,4,9,-1.000000000e+00f},
    {13,1,2,9,2.000000000e+00f},
    {7,0,9,6,-1.000000000e+00f},
    {10,0,3,6,3.000000000e+00f},
    {12,2,6,9,-1.000000000e+00f},
    {12,2,3,9,2.000000000e+00f},
    {6,2,6,9,-1.000000000e+00f},
    {9,2,3,9,2.000000000e+00f},
    {6,18,12,6,-1.000000000e+00f},
    {6,20,12,2,3.000000000e+00f},
    {7,6,6,9,-1.000000000e+00f},
    {9,6,2,9,3.000000000e+00f},
    {7,7,12,3,-1.000000000e+00f},
    {7,7,6,3,2.000000000e+00f},
    {8,3,8,21,-1.000000000e+00f},
    {8,10,8,7,3.000000000e+00f},
    {7,4,10,12,-1.000000000e+00f},
    {7,8,10,4,3.000000000e+00f},
    {0,1,6,9,-1.000000000e+00f},
    {0,4,6,3,3.000000000e+00f},
    {15,2,2,20,-1.000000000e+00f},
    {15,2,1,20,2.000000000e+00f},
    {0,3,6,9,-1.000000000e+00f},
    {0,6,6,3,3.000000000e+00f},
    {15,3,2,21,-1.000000000e+00f},
    {15,3,1,21,2.000000000e+00f},
    {7,0,2,23,-1.000000000e+00f},
    {8,0,1,23,2.000000000e+00f},
    {15,8,9,4,-1.000000000e+00f},
    {15,10,9,2,2.000000000e+00f},
    {0,8,9,4,-1.000000000e+00f},
    {0,10,9,2,2.000000000e+00f},
    {8,14,9,6,-1.000000000e+00f},
    {8,16,9,2,3.000000000e+00f},
    {0,14,9,6,-1.000000000e+00f},
    {0,16,9,2,3.000000000e+00f},
    {3,10,18,4,-1.000000000e+00f},
    {9,10,6,4,3.000000000e+00f},
    {0,0,24,19,-1.000000000e+00f},
    {8,0,8,19,3.000000000e+00f},
    {9,1,8,12,-1.000000000e+00f},
    {9,7,8,6,2.000000000e+00f},
    {10,6,4,10,-1.000000000e+00f},
    {12,6,2,10,2.000000000e+00f},
    {7,9,10,12,-1.000000000e+00f},
    {12,9,5,6,2.000000000e+00f},
    {7,15,5,6,2.000000000e+00f},
    {5,0,3,19,-1.000000000e+00f},
    {6,0,1,19,3.000000000e+00f},
    {14,0,6,10,-1.000000000e+00f},
    {16,0,2,10,3.000000000e+00f},
    {2,0,6,12,-1.000000000e+00f},
    {2,0,3,6,2.000000000e+00f},
    {5,6,3,6,2.000000000e+00f},
    {0,11,24,2,-1.000000000e+00f},
    {0,12,24,1,2.000000000e+00f},
    {4,9,13,4,-1.000000000e+00f},
    {4,11,13,2,2.000000000e+00f},
    {9,8,6,9,-1.000000000e+00f},
    {9,11,6,3,3.000000000e+00f},
    {0,12,16,4,-1.000000000e+00f},
    {0,14,16,2,2.000000000e+00f},
    {18,12,6,9,-1.000000000e+00f},
    {18,15,6,3,3.000000000e+00f},
    {0,12,6,9,-1.000000000e+00f},
    {0,15,6,3,3.000000000e+00f},
    {8,7,10,4,-1.000000000e+00f},
    {8,7,5,4,2.000000000e+00f},
    {8,7,6,9,-1.000000000e+00f},
    {10,7,2,9,3.000000000e+00f},
    {11,0,6,9,-1.000000000e+00f},
    {13,0,2,9,3.000000000e+00f},
    {7,0,6,9,-1.000000000e+00f},
    {9,0,2,9,3.000000000e+00f},
    {12,3,6,15,-1.000000000e+00f},
    {14,3,2,15,3.000000000e+00f},
    {6,3,6,15,-1.000000000e+00f},
    {8,3,2,15,3.000000000e+00f},
    {15,2,9,4,-1.000000000e+00f},
    {15,4,9,2,2.000000000e+00f},
    {5,10,6,7,-1.000000000e+00f},
    {8,10,3,7,2.000000000e+00f},
    {9,14,6,10,-1.000000000e+00f},
    {9,19,6,5,2.000000000e+00f},
    {7,13,5,8,-1.000000000e+00f},
    {7,17,5,4,2.000000000e+00f},
    {14,5,3,16,-1.000000000e+00f},
    {14,13,3,8,2.000000000e+00f},
    {2,17,18,3,-1.000000000e+00f},
    {2,18,18,1,3.000000000e+00f},
    {5,18,19,3,-1.000000000e+00f},
    {5,19,19,1,3.000000000e+00f},
    {9,0,6,9,-1.000000000e+00f},
    {11,0,2,9,3.000000000e+00f},
    {12,4,3,18,-1.000000000e+00f},
    {13,4,1,18,3.000000000e+00f},
    {9,4,3,18,-1.000000000e+00f},
    {10,4,1,18,3.000000000e+00f},
    {3,3,18,9,-1.000000000e+00f},
    {9,3,6,9,3.000000000e+00f},
    {6,1,6,14,-1.000000000e+00f},
    {8,1,2,14,3.000000000e+00f},
    {12,16,9,6,-1.000000000e+00f},
    {12,19,9,3,2.000000000e+00f},
    {1,3,20,16,-1.000000000e+00f},
    {1,3,10,8,2.000000000e+00f},
    {11,11,10,8,2.000000000e+00f},
    {12,5,6,12,-1.000000000e+00f},
    {15,5,3,6,2.000000000e+00f},
    {12,11,3,6,2.000000000e+00f},
    {1,2,22,16,-1.000000000e+00f},
    {1,2,11,8,2.000000000e+00f},
    {12,10,11,8,2.000000000e+00f},
    {10,14,5,10,-1.000000000e+00f},
    {10,19,5,5,2.000000000e+00f},
    {3,21,18,3,-1.000000000e+00f},
    {3,22,18,1,3.000000000e+00f},
    {10,14,6,10,-1.000000000e+00f},
    {12,14,2,10,3.000000000e+00f},
    {0,2,24,4,-1.000000000e+00f},
    {8,2,8,4,3.000000000e+00f},
    {6,4,12,9,-1.000000000e+00f},
    {6,7,12,3,3.000000000e+00f},
    {6,6,12,5,-1.000000000e+00f},
    {10,6,4,5,3.000000000e+00f},
    {5,8,14,12,-1.000000000e+00f},
    {5,12,14,4,3.000000000e+00f},
    {4,14,8,10,-1.000000000e+00f},
    {4,14,4,5,2.000000000e+00f},
    {8,19,4,5,2.000000000e+00f},
    {11,6,5,14,-1.000000000e+00f},
    {11,13,5,7,2.000000000e+00f},
    {7,6,3,16,-1.000000000e+00f},
    {7,14,3,8,2.000000000e+00f},
    {3,7,18,8,-1.000000000e+00f},
    {9,7,6,8,3.000000000e+00f},
    {2,3,20,2,-1.000000000e+00f},
    {2,4,20,1,2.000000000e+00f},
    {3,12,19,6,-1.000000000e+00f},
    {3,14,19,2,3.000000000e+00f},
    {8,6,6,9,-1.000000000e+00f},
    {10,6,2,9,3.000000000e+00f},
    {16,6,6,14,-1.000000000e+00f},
    {16,6,3,14,2.000000000e+00f},
    {7,9,6,12,-1.000000000e+00f},
    {9,9,2,12,3.000000000e+00f},
    {18,6,6,18,-1.000000000e+00f},
    {21,6,3,9,2.000000000e+00f},
    {18,15,3,9,2.000000000e+00f},
    {0,6,6,18,-1.000000000e+00f},
    {0,6,3,9,2.000000000e+00f},
    {3,15,3,9,2.000000000e+00f},
    {18,2,6,9,-1.000000000e+00f},
    {18,5,6,3,3.000000000e+00f},
    {3,18,15,6,-1.000000000e+00f},
    {3,20,15,2,3.000000000e+00f},
    {18,2,6,9,-1.000000000e+00f},
    {18,5,6,3,3.000000000e+00f},
    {0,2,6,9,-1.000000000e+00f},
    {0,5,6,3,3.000000000e+00f},
    {5,10,18,2,-1.000000000e+00f},
    {5,11,18,1,2.000000000e+00f},
    {6,0,12,6,-1.000000000e+00f},
    {6,2,12,2,3.000000000e+00f},
    {10,0,6,9,-1.000000000e+00f},
    {12,0,2,9,3.000000000e+00f},
    {8,0,6,9,-1.000000000e+00f},
    {10,0,2,9,3.000000000e+00f},
    {15,12,9,6,-1.000000000e+00f},
    {15,14,9,2,3.000000000e+00f},
    {3,6,13,6,-1.000000000e+00f},
    {3,8,13,2,3.000000000e+00f},
    {15,12,9,6,-1.000000000e+00f},
    {15,14,9,2,3.000000000e+00f},
    {2,5,6,15,-1.000000000e+00f},
    {5,5,3,15,2.000000000e+00f},
    {8,8,9,6,-1.000000000e+00f},
    {11,8,3,6,3.000000000e+00f},
    {8,6,3,14,-1.000000000e+00f},
    {8,13,3,7,2.000000000e+00f},
    {15,12,9,6,-1.000000000e+00f},
    {15,14,9,2,3.000000000e+00f},
    {4,12,10,4,-1.000000000e+00f},
    {9,12,5,4,2.000000000e+00f},
    {13,1,4,19,-1.000000000e+00f},
    {13,1,2,19,2.000000000e+00f},
    {7,1,4,19,-1.000000000e+00f},
    {9,1,2,19,2.000000000e+00f},
    {18,9,6,9,-1.000000000e+00f},
    {18,12,6,3,3.000000000e+00f},
    {1,21,18,3,-1.000000000e+00f},
    {1,22,18,1,3.000000000e+00f},
    {14,13,10,9,-1.000000000e+00f},
    {14,16,10,3,3.000000000e+00f},
    {1,13,22,4,-1.000000000e+00f},
    {1,13,11,2,2.000000000e+00f},
    {12,15,11,2,2.000000000e+00f},
    {4,6,16,6,-1.000000000e+00f},
    {12,6,8,3,2.000000000e+00f},
    {4,9,8,3,2.000000000e+00f},
    {1,0,18,22,-1.000000000e+00f},
    {1,0,9,11,2.000000000e+00f},
    {10,11,9,11,2.000000000e+00f},
    {10,7,8,14,-1.000000000e+00f},
    {14,7,4,7,2.000000000e+00f},
    {10,14,4,7,2.000000000e+00f},
    {0,4,6,20,-1.000000000e+00f},
    {0,4,3,10,2.000000000e+00f},
    {3,14,3,10,2.000000000e+00f},
    {15,0,6,9,-1.000000000e+00f},
    {17,0,2,9,3.000000000e+00f},
    {3,0,6,9,-1.000000000e+00f},
    {5,0,2,9,3.000000000e+00f},
    {15,12,6,12,-1.000000000e+00f},
    {18,12,3,6,2.000000000e+00f},
    {15,18,3,6,2.000000000e+00f},
    {3,12,6,12,-1.000000000e+00f},
    {3,12,3,6,2.000000000e+00f},
    {6,18,3,6,2.000000000e+00f},
    {15,12,9,6,-1.000000000e+00f},
    {15,14,9,2,3.000000000e+00f},
    {0,12,9,6,-1.000000000e+00f},
    {0,14,9,2,3.000000000e+00f},
    {4,14,19,3,-1.000000000e+00f},
    {4,15,19,1,3.000000000e+00f},
    {2,13,19,3,-1.000000000e+00f},
    {2,14,19,1,3.000000000e+00f},
    {14,15,10,6,-1.000000000e+00f},
    {14,17,10,2,3.000000000e+00f},
    {6,0,10,12,-1.000000000e+00f},
    {6,0,5,6,2.000000000e+00f},
    {11,6,5,6,2.000000000e+00f},
    {17,1,6,12,-1.000000000e+00f},
    {20,1,3,6,2.000000000e+00f},
    {17,7,3,6,2.000000000e+00f},
    {1,1,6,12,-1.000000000e+00f},
    {1,1,3,6,2.000000000e+00f},
    {4,7,3,6,2.000000000e+00f},
    {16,14,6,9,-1.000000000e+00f},
    {16,17,6,3,3.000000000e+00f},
    {7,3,9,12,-1.000000000e+00f},
    {7,9,9,6,2.000000000e+00f},
    {12,1,4,12,-1.000000000e+00f},
    {12,7,4,6,2.000000000e+00f},
    {4,0,14,8,-1.000000000e+00f},
    {4,4,14,4,2.000000000e+00f},
    {10,6,6,9,-1.000000000e+00f},
    {12,6,2,9,3.000000000e+00f},
    {2,10,18,3,-1.000000000e+00f},
    {8,10,6,3,3.000000000e+00f},
    {15,15,9,6,-1.000000000e+00f},
    {15,17,9,2,3.000000000e+00f},
    {0,1,21,23,-1.000000000e+00f},
    {7,1,7,23,3.000000000e+00f},
    {6,9,17,4,-1.000000000e+00f},
    {6,11,17,2,2.000000000e+00f},
    {1,0,11,18,-1.000000000e+00f},
    {1,6,11,6,3.000000000e+00f},
    {6,15,13,6,-1.000000000e+00f},
    {6,17,13,2,3.000000000e+00f},
    {0,15,9,6,-1.000000000e+00f},
    {0,17,9,2,3.000000000e+00f},
    {8,7,15,4,-1.000000000e+00f},
    {13,7,5,4,3.000000000e+00f},
    {9,12,6,9,-1.000000000e+00f},
    {9,15,6,3,3.000000000e+00f},
    {6,8,18,3,-1.000000000e+00f},
    {12,8,6,3,3.000000000e+00f},
    {0,14,24,4,-1.000000000e+00f},
    {8,14,8,4,3.000000000e+00f},
    {16,10,3,12,-1.000000000e+00f},
    {16,16,3,6,2.000000000e+00f},
    {0,3,24,3,-1.000000000e+00f},
    {0,4,24,1,3.000000000e+00f},
    {14,17,10,6,-1.000000000e+00f},
    {14,19,10,2,3.000000000e+00f},
    {1,13,18,3,-1.000000000e+00f},
    {7,13,6,3,3.000000000e+00f},
    {5,0,18,9,-1.000000000e+00f},
    {5,3,18,3,3.000000000e+00f},
    {4,3,16,9,-1.000000000e+00f},
    {4,6,16,3,3.000000000e+00f},
    {16,5,3,12,-1.000000000e+00f},
    {16,11,3,6,2.000000000e+00f},
    {0,7,18,4,-1.000000000e+00f},
    {6,7,6,4,3.000000000e+00f},
    {10,6,6,9,-1.000000000e+00f},
    {12,6,2,9,3.000000000e+00f},
    {9,8,6,10,-1.000000000e+00f},
    {11,8,2,10,3.000000000e+00f},
    {9,15,6,9,-1.000000000e+00f},
    {11,15,2,9,3.000000000e+00f},
    {3,1,18,21,-1.000000000e+00f},
    {12,1,9,21,2.000000000e+00f},
    {6,8,12,7,-1.000000000e+00f},
    {6,8,6,7,2.000000000e+00f},
    {8,5,6,9,-1.000000000e+00f},
    {10,5,2,9,3.000000000e+00f},
    {0,2,24,4,-1.000000000e+00f},
    {8,2,8,4,3.000000000e+00f},
    {14,7,5,12,-1.000000000e+00f},
    {14,11,5,4,3.000000000e+00f},
    {5,7,5,12,-1.000000000e+00f},
    {5,11,5,4,3.000000000e+00f},
    {9,6,6,9,-1.000000000e+00f},
    {11,6,2,9,3.000000000e+00f},
    {0,1,6,17,-1.000000000e+00f},
    {3,1,3,17,2.000000000e+00f},
    {3,1,19,9,-1.000000000e+00f},
    {3,4,19,3,3.000000000e+00f},
    {3,18,12,6,-1.000000000e+00f},
    {3,18,6,3,2.000000000e+00f},
    {9,21,6,3,2.000000000e+00f},
    {20,4,4,19,-1.000000000e+00f},
    {20,4,2,19,2.000000000e+00f},
    {0,16,10,7,-1.000000000e+00f},
    {5,16,5,7,2.000000000e+00f},
    {8,7,10,12,-1.000000000e+00f},
    {13,7,5,6,2.000000000e+00f},
    {8,13,5,6,2.000000000e+00f},
    {6,7,10,12,-1.000000000e+00f},
    {6,7,5,6,2.000000000e+00f},
    {11,13,5,6,2.000000000e+00f},
    {9,2,9,6,-1.000000000e+00f},
    {12,2,3,6,3.000000000e+00f},
    {1,20,21,4,-1.000000000e+00f},
    {8,20,7,4,3.000000000e+00f},
    {9,12,9,6,-1.000000000e+00f},
    {9,14,9,2,3.000000000e+00f},
    {7,2,9,6,-1.000000000e+00f},
    {10,2,3,6,3.000000000e+00f},
    {13,0,4,14,-1.000000000e+00f},
    {13,0,2,14,2.000000000e+00f},
    {7,0,4,14,-1.000000000e+00f},
    {9,0,2,14,2.000000000e+00f},
    {14,15,9,6,-1.000000000e+00f},
    {14,17,9,2,3.000000000e+00f},
    {2,8,18,5,-1.000000000e+00f},
    {8,8,6,5,3.000000000e+00f},
    {18,3,6,11,-1.000000000e+00f},
    {20,3,2,11,3.000000000e+00f},
    {6,5,11,14,-1.000000000e+00f},
    {6,12,11,7,2.000000000e+00f},
    {18,4,6,9,-1.000000000e+00f},
    {18,7,6,3,3.000000000e+00f},
    {7,6,9,6,-1.000000000e+00f},
    {7,8,9,2,3.000000000e+00f},
    {18,4,6,9,-1.000000000e+00f},
    {18,7,6,3,3.000000000e+00f},
    {0,4,6,9,-1.000000000e+00f},
    {0,7,6,3,3.000000000e+00f},
    {9,4,9,4,-1.000000000e+00f},
    {9,6,9,2,2.000000000e+00f},
    {0,22,19,2,-1.000000000e+00f},
    {0,23,19,1,2.000000000e+00f},
    {17,14,6,9,-1.000000000e+00f},
    {17,17,6,3,3.000000000e+00f},
    {1,14,6,9,-1.000000000e+00f},
    {1,17,6,3,3.000000000e+00f},
    {14,11,4,9,-1.000000000e+00f},
    {14,11,2,9,2.000000000e+00f},
    {6,11,4,9,-1.000000000e+00f},
    {8,11,2,9,2.000000000e+00f},
    {3,9,18,7,-1.000000000e+00f},
    {9,9,6,7,3.000000000e+00f},
    {9,12,6,10,-1.000000000e+00f},
    {9,17,6,5,2.000000000e+00f},
    {12,0,6,9,-1.000000000e+00f},
    {14,0,2,9,3.000000000e+00f},
    {6,0,6,9,-1.000000000e+00f},
    {8,0,2,9,3.000000000e+00f},
    {6,17,18,3,-1.000000000e+00f},
    {6,18,18,1,3.000000000e+00f},
    {1,17,18,3,-1.000000000e+00f},
    {1,18,18,1,3.000000000e+00f},
    {10,6,11,12,-1.000000000e+00f},
    {10,12,11,6,2.000000000e+00f},
    {5,6,14,6,-1.000000000e+00f},
    {5,6,7,3,2.000000000e+00f},
    {12,9,7,3,2.000000000e+00f},
    {5,4,15,4,-1.000000000e+00f},
    {5,6,15,2,2.000000000e+00f},
    {0,0,22,2,-1.000000000e+00f},
    {0,1,22,1,2.000000000e+00f},
    {0,0,24,24,-1.000000000e+00f},
    {8,0,8,24,3.000000000e+00f},
    {1,15,18,4,-1.000000000e+00f},
    {10,15,9,4,2.000000000e+00f},
    {6,8,12,9,-1.000000000e+00f},
    {6,11,12,3,3.000000000e+00f},
    {4,12,7,12,-1.000000000e+00f},
    {4,16,7,4,3.000000000e+00f},
    {1,2,22,6,-1.000000000e+00f},
    {12,2,11,3,2.000000000e+00f},
    {1,5,11,3,2.000000000e+00f},
    {5,20,14,3,-1.000000000e+00f},
    {12,20,7,3,2.000000000e+00f},
    {0,0,24,16,-1.000000000e+00f},
    {12,0,12,8,2.000000000e+00f},
    {0,8,12,8,2.000000000e+00f},
    {3,13,18,4,-1.000000000e+00f},
    {3,13,9,2,2.000000000e+00f},
    {12,15,9,2,2.000000000e+00f},
    {2,10,22,2,-1.000000000e+00f},
    {2,11,22,1,2.000000000e+00f},
    {6,3,11,8,-1.000000000e+00f},
    {6,7,11,4,2.000000000e+00f},
    {14,5,6,6,-1.000000000e+00f},
    {14,8,6,3,2.000000000e+00f},
    {0,7,24,6,-1.000000000e+00f},
    {0,9,24,2,3.000000000e+00f},
    {14,0,10,10,-1.000000000e+00f},
    {19,0,5,5,2.000000000e+00f},
    {14,5,5,5,2.000000000e+00f},
    {0,0,10,10,-1.000000000e+00f},
    {0,0,5,5,2.000000000e+00f},
    {5,5,5,5,2.000000000e+00f},
    {0,1,24,4,-1.000000000e+00f},
    {12,1,12,2,2.000000000e+00f},
    {0,3,12,2,2.000000000e+00f},
    {0,17,18,3,-1.000000000e+00f},
    {0,18,18,1,3.000000000e+00f},
    {5,15,16,6,-1.000000000e+00f},
    {13,15,8,3,2.000000000e+00f},
    {5,18,8,3,2.000000000e+00f},
    {3,15,16,6,-1.000000000e+00f},
    {3,15,8,3,2.000000000e+00f},
    {11,18,8,3,2.000000000e+00f},
    {6,16,18,3,-1.000000000e+00f},
    {6,17,18,1,3.000000000e+00f},
    {0,13,21,10,-1.000000000e+00f},
    {0,18,21,5,2.000000000e+00f},
    {13,0,6,24,-1.000000000e+00f},
    {15,0,2,24,3.000000000e+00f},
    {7,4,6,11,-1.000000000e+00f},
    {9,4,2,11,3.000000000e+00f},
    {9,5,9,6,-1.000000000e+00f},
    {12,5,3,6,3.000000000e+00f},
    {1,4,2,20,-1.000000000e+00f},
    {1,14,2,10,2.000000000e+00f},
    {13,0,6,24,-1.000000000e+00f},
    {15,0,2,24,3.000000000e+00f},
    {5,0,6,24,-1.000000000e+00f},
    {7,0,2,24,3.000000000e+00f},
    {16,7,6,14,-1.000000000e+00f},
    {19,7,3,7,2.000000000e+00f},
    {16,14,3,7,2.000000000e+00f},
    {4,7,4,12,-1.000000000e+00f},
    {6,7,2,12,2.000000000e+00f},
    {0,5,24,14,-1.000000000e+00f},
    {8,5,8,14,3.000000000e+00f},
    {5,13,10,6,-1.000000000e+00f},
    {5,15,10,2,3.000000000e+00f},
    {12,0,6,9,-1.000000000e+00f},
    {14,0,2,9,3.000000000e+00f},
    {2,7,6,14,-1.000000000e+00f},
    {2,7,3,7,2.000000000e+00f},
    {5,14,3,7,2.000000000e+00f},
    {15,2,9,15,-1.000000000e+00f},
    {18,2,3,15,3.000000000e+00f},
    {0,2,6,9,-1.000000000e+00f},
    {2,2,2,9,3.000000000e+00f},
    {12,2,10,14,-1.000000000e+00f},
    {17,2,5,7,2.000000000e+00f},
    {12,9,5,7,2.000000000e+00f},
    {11,6,2,18,-1.000000000e+00f},
    {12,6,1,18,2.000000000e+00f},
    {9,5,15,6,-1.000000000e+00f},
    {14,5,5,6,3.000000000e+00f},
    {8,6,6,10,-1.000000000e+00f},
    {10,6,2,10,3.000000000e+00f},
    {12,0,6,9,-1.000000000e+00f},
    {14,0,2,9,3.000000000e+00f},
    {3,3,9,7,-1.000000000e+00f},
    {6,3,3,7,3.000000000e+00f},
    {6,7,14,3,-1.000000000e+00f},
    {6,7,7,3,2.000000000e+00f},
    {7,7,8,6,-1.000000000e+00f},
    {11,7,4,6,2.000000000e+00f},
    {12,7,7,12,-1.000000000e+00f},
    {12,13,7,6,2.000000000e+00f},
    {10,6,4,18,-1.000000000e+00f},
    {10,6,2,9,2.000000000e+00f},
    {12,15,2,9,2.000000000e+00f},
    {16,14,6,9,-1.000000000e+00f},
    {16,17,6,3,3.000000000e+00f},
    {4,0,6,13,-1.000000000e+00f},
    {6,0,2,13,3.000000000e+00f},
    {2,2,21,3,-1.000000000e+00f},
    {9,2,7,3,3.000000000e+00f},
    {5,4,5,12,-1.000000000e+00f},
    {5,8,5,4,3.000000000e+00f},
    {10,3,4,10,-1.000000000e+00f},
    {10,8,4,5,2.000000000e+00f},
    {8,4,5,8,-1.000000000e+00f},
    {8,8,5,4,2.000000000e+00f},
    {6,0,11,9,-1.000000000e+00f},
    {6,3,11,3,3.000000000e+00f},
    {6,6,12,5,-1.000000000e+00f},
    {10,6,4,5,3.000000000e+00f},
    {0,0,24,5,-1.000000000e+00f},
    {8,0,8,5,3.000000000e+00f},
    {1,10,23,6,-1.000000000e+00f},
    {1,12,23,2,3.000000000e+00f},
    {3,21,18,3,-1.000000000e+00f},
    {9,21,6,3,3.000000000e+00f},
    {3,6,21,6,-1.000000000e+00f},
    {3,8,21,2,3.000000000e+00f},
    {0,5,6,12,-1.000000000e+00f},
    {2,5,2,12,3.000000000e+00f},
    {10,2,4,15,-1.000000000e+00f},
    {10,7,4,5,3.000000000e+00f},
    {8,7,8,10,-1.000000000e+00f},
    {8,12,8,5,2.000000000e+00f},
    {5,7,15,12,-1.000000000e+00f},
    {10,7,5,12,3.000000000e+00f},
    {0,17,10,6,-1.000000000e+00f},
    {0,19,10,2,3.000000000e+00f},
    {14,18,9,6,-1.000000000e+00f},
    {14,20,9,2,3.000000000e+00f},
    {9,6,6,16,-1.000000000e+00f},
    {9,14,6,8,2.000000000e+00f},
    {14,18,9,6,-1.000000000e+00f},
    {14,20,9,2,3.000000000e+00f},
    {1,18,9,6,-1.000000000e+00f},
    {1,20,9,2,3.000000000e+00f},
    {15,9,9,6,-1.000000000e+00f},
    {15,11,9,2,3.000000000e+00f},
    {0,9,9,6,-1.000000000e+00f},
    {0,11,9,2,3.000000000e+00f},
    {17,3,6,9,-1.000000000e+00f},
    {19,3,2,9,3.000000000e+00f},
    {2,17,18,3,-1.000000000e+00f},
    {2,18,18,1,3.000000000e+00f},
    {3,15,21,6,-1.000000000e+00f},
    {3,17,21,2,3.000000000e+00f},
    {9,17,6,6,-1.000000000e+00f},
    {9,20,6,3,2.000000000e+00f},
    {18,3,6,9,-1.000000000e+00f},
    {18,6,6,3,3.000000000e+00f},
    {0,3,6,9,-1.000000000e+00f},
    {0,6,6,3,3.000000000e+00f},
    {4,0,16,10,-1.000000000e+00f},
    {12,0,8,5,2.000000000e+00f},
    {4,5,8,5,2.000000000e+00f},
    {2,0,10,16,-1.000000000e+00f},
    {2,0,5,8,2.000000000e+00f},
    {7,8,5,8,2.000000000e+00f},
    {14,0,10,5,-1.000000000e+00f},
    {14,0,5,5,2.000000000e+00f},
    {0,0,10,5,-1.000000000e+00f},
    {5,0,5,5,2.000000000e+00f},
    {18,3,6,10,-1.000000000e+00f},
    {18,3,3,10,2.000000000e+00f},
    {5,11,12,6,-1.000000000e+00f},
    {5,11,6,3,2.000000000e+00f},
    {11,14,6,3,2.000000000e+00f},
    {21,0,3,18,-1.000000000e+00f},
    {22,0,1,18,3.000000000e+00f},
    {6,0,6,9,-1.000000000e+00f},
    {8,0,2,9,3.000000000e+00f},
    {8,8,9,7,-1.000000000e+00f},
    {11,8,3,7,3.000000000e+00f},
    {7,12,8,10,-1.000000000e+00f},
    {7,12,4,5,2.000000000e+00f},
    {11,17,4,5,2.000000000e+00f},
    {21,0,3,18,-1.000000000e+00f},
    {22,0,1,18,3.000000000e+00f},
    {10,6,4,9,-1.000000000e+00f},
    {12,6,2,9,2.000000000e+00f},
    {15,0,9,6,-1.000000000e+00f},
    {15,2,9,2,3.000000000e+00f},
    {0,2,24,3,-1.000000000e+00f},
    {0,3,24,1,3.000000000e+00f},
    {11,7,6,9,-1.000000000e+00f},
    {13,7,2,9,3.000000000e+00f},
    {7,6,6,10,-1.000000000e+00f},
    {9,6,2,10,3.000000000e+00f},
    {12,1,6,12,-1.000000000e+00f},
    {14,1,2,12,3.000000000e+00f},
    {6,4,12,12,-1.000000000e+00f},
    {6,10,12,6,2.000000000e+00f},
    {14,3,2,21,-1.000000000e+00f},
    {14,3,1,21,2.000000000e+00f},
    {6,1,12,8,-1.000000000e+00f},
    {6,5,12,4,2.000000000e+00f},
    {3,0,18,8,-1.000000000e+00f},
    {3,4,18,4,2.000000000e+00f},
    {3,0,18,3,-1.000000000e+00f},
    {3,1,18,1,3.000000000e+00f},
    {0,13,24,4,-1.000000000e+00f},
    {12,13,12,2,2.000000000e+00f},
    {0,15,12,2,2.000000000e+00f},
    {10,5,4,9,-1.000000000e+00f},
    {12,5,2,9,2.000000000e+00f},
    {11,1,6,9,-1.000000000e+00f},
    {13,1,2,9,3.000000000e+00f},
    {6,2,6,22,-1.000000000e+00f},
    {8,2,2,22,3.000000000e+00f},
    {16,10,8,14,-1.000000000e+00f},
    {20,10,4,7,2.000000000e+00f},
    {16,17,4,7,2.000000000e+00f},
    {3,4,16,15,-1.000000000e+00f},
    {3,9,16,5,3.000000000e+00f},
    {16,10,8,14,-1.000000000e+00f},
    {20,10,4,7,2.000000000e+00f},
    {16,17,4,7,2.000000000e+00f},
    {0,10,8,14,-1.000000000e+00f},
    {0,10,4,7,2.000000000e+00f},
    {4,17,4,7,2.000000000e+00f},
    {10,14,11,6,-1.000000000e+00f},
    {10,17,11,3,2.000000000e+00f},
    {0,7,24,9,-1.000000000e+00f},
    {8,7,8,9,3.000000000e+00f},
    {13,1,4,16,-1.000000000e+00f},
    {13,1,2,16,2.000000000e+00f},
    {7,1,4,16,-1.000000000e+00f},
    {9,1,2,16,2.000000000e+00f},
    {5,5,16,8,-1.000000000e+00f},
    {13,5,8,4,2.000000000e+00f},
    {5,9,8,4,2.000000000e+00f},
    {0,9,6,9,-1.000000000e+00f},
    {0,12,6,3,3.000000000e+00f},
    {6,16,18,3,-1.000000000e+00f},
    {6,17,18,1,3.000000000e+00f},
    {3,12,6,9,-1.000000000e+00f},
    {3,15,6,3,3.000000000e+00f},
    {8,14,9,6,-1.000000000e+00f},
    {8,16,9,2,3.000000000e+00f},
    {2,13,8,10,-1.000000000e+00f},
    {2,13,4,5,2.000000000e+00f},
    {6,18,4,5,2.000000000e+00f},
    {15,5,3,18,-1.000000000e+00f},
    {15,11,3,6,3.000000000e+00f},
    {3,5,18,3,-1.000000000e+00f},
    {3,6,18,1,3.000000000e+00f},
    {17,5,6,11,-1.000000000e+00f},
    {19,5,2,11,3.000000000e+00f},
    {1,5,6,11,-1.000000000e+00f},
    {3,5,2,11,3.000000000e+00f},
    {19,1,4,9,-1.000000000e+00f},
    {19,1,2,9,2.000000000e+00f},
    {1,1,4,9,-1.000000000e+00f},
    {3,1,2,9,2.000000000e+00f},
    {4,15,18,9,-1.000000000e+00f},
    {4,15,9,9,2.000000000e+00f},
    {6,9,12,4,-1.000000000e+00f},
    {6,11,12,2,2.000000000e+00f},
    {15,2,9,6,-1.000000000e+00f},
    {15,4,9,2,3.000000000e+00f},
    {0,2,9,6,-1.000000000e+00f},
    {0,4,9,2,3.000000000e+00f},
    {15,0,6,17,-1.000000000e+00f},
    {17,0,2,17,3.000000000e+00f},
    {3,0,6,17,-1.000000000e+00f},
    {5,0,2,17,3.000000000e+00f},
    {8,17,9,4,-1.000000000e+00f},
    {8,19,9,2,2.000000000e+00f},
    {6,5,3,18,-1.000000000e+00f},
    {6,11,3,6,3.000000000e+00f},
    {5,2,14,12,-1.000000000e+00f},
    {5,8,14,6,2.000000000e+00f},
    {10,2,3,12,-1.000000000e+00f},
    {10,8,3,6,2.000000000e+00f},
    {10,7,14,15,-1.000000000e+00f},
    {10,12,14,5,3.000000000e+00f},
    {0,7,14,15,-1.000000000e+00f},
    {0,12,14,5,3.000000000e+00f},
    {15,0,9,6,-1.000000000e+00f},
    {15,2,9,2,3.000000000e+00f},
    {0,0,9,6,-1.000000000e+00f},
    {0,2,9,2,3.000000000e+00f},
    {12,6,6,14,-1.000000000e+00f},
    {14,6,2,14,3.000000000e+00f},
    {9,7,6,9,-1.000000000e+00f},
    {11,7,2,9,3.000000000e+00f},
    {12,6,6,15,-1.000000000e+00f},
    {14,6,2,15,3.000000000e+00f},
    {6,6,6,15,-1.000000000e+00f},
    {8,6,2,15,3.000000000e+00f},
    {15,3,8,9,-1.000000000e+00f},
    {15,3,4,9,2.000000000e+00f},
    {0,0,9,21,-1.000000000e+00f},
    {3,0,3,21,3.000000000e+00f},
    {11,9,8,12,-1.000000000e+00f},
    {11,13,8,4,3.000000000e+00f},
    {6,7,10,12,-1.000000000e+00f},
    {6,7,5,6,2.000000000e+00f},
    {11,13,5,6,2.000000000e+00f},
    {10,6,4,18,-1.000000000e+00f},
    {12,6,2,9,2.000000000e+00f},
    {10,15,2,9,2.000000000e+00f},
    {0,0,6,9,-1.000000000e+00f},
    {0,3,6,3,3.000000000e+00f},
    {3,14,18,3,-1.000000000e+00f},
    {3,15,18,1,3.000000000e+00f},
    {3,14,8,10,-1.000000000e+00f},
    {3,14,4,5,2.000000000e+00f},
    {7,19,4,5,2.000000000e+00f},
    {0,12,24,4,-1.000000000e+00f},
    {12,12,12,2,2.000000000e+00f},
    {0,14,12,2,2.000000000e+00f},
    {0,2,3,20,-1.000000000e+00f},
    {1,2,1,20,3.000000000e+00f},
    {12,16,10,8,-1.000000000e+00f},
    {17,16,5,4,2.000000000e+00f},
    {12,20,5,4,2.000000000e+00f},
    {2,16,10,8,-1.000000000e+00f},
    {2,16,5,4,2.000000000e+00f},
    {7,20,5,4,2.000000000e+00f},
    {7,0,10,9,-1.000000000e+00f},
    {7,3,10,3,3.000000000e+00f},
    {0,0,24,3,-1.000000000e+00f},
    {8,0,8,3,3.000000000e+00f},
    {3,8,15,4,-1.000000000e+00f},
    {3,10,15,2,2.000000000e+00f},
    {6,5,12,6,-1.000000000e+00f},
    {10,5,4,6,3.000000000e+00f},
    {5,13,14,6,-1.000000000e+00f},
    {5,16,14,3,2.000000000e+00f},
    {11,14,4,10,-1.000000000e+00f},
    {11,19,4,5,2.000000000e+00f},
    {0,6,6,7,-1.000000000e+00f},
    {3,6,3,7,2.000000000e+00f},
    {18,0,6,6,-1.000000000e+00f},
    {18,0,3,6,2.000000000e+00f},
    {3,1,18,3,-1.000000000e+00f},
    {3,2,18,1,3.000000000e+00f},
    {9,6,14,18,-1.000000000e+00f},
    {9,12,14,6,3.000000000e+00f},
    {0,0,6,6,-1.000000000e+00f},
    {3,0,3,6,2.000000000e+00f},
    {13,11,6,6,-1.000000000e+00f},
    {13,11,3,6,2.000000000e+00f},
    {0,20,24,3,-1.000000000e+00f},
    {8,20,8,3,3.000000000e+00f},
    {13,11,6,7,-1.000000000e+00f},
    {13,11,3,7,2.000000000e+00f},
    {4,12,10,6,-1.000000000e+00f},
    {4,14,10,2,3.000000000e+00f},
    {13,11,6,6,-1.000000000e+00f},
    {13,11,3,6,2.000000000e+00f},
    {5,11,6,7,-1.000000000e+00f},
    {8,11,3,7,2.000000000e+00f},
    {7,4,11,12,-1.000000000e+00f},
    {7,8,11,4,3.000000000e+00f},
    {6,15,10,4,-1.000000000e+00f},
    {6,17,10,2,2.000000000e+00f},
    {14,0,6,9,-1.000000000e+00f},
    {16,0,2,9,3.000000000e+00f},
    {4,0,6,9,-1.000000000e+00f},
    {6,0,2,9,3.000000000e+00f},
    {11,2,4,15,-1.000000000e+00f},
    {11,7,4,5,3.000000000e+00f},
    {0,0,20,3,-1.000000000e+00f},
    {0,1,20,1,3.000000000e+00f},
    {13,18,10,6,-1.000000000e+00f},
    {13,20,10,2,3.000000000e+00f},
    {2,7,6,11,-1.000000000e+00f},
    {5,7,3,11,2.000000000e+00f},
    {10,14,10,9,-1.000000000e+00f},
    {10,17,10,3,3.000000000e+00f},
    {8,2,4,9,-1.000000000e+00f},
    {10,2,2,9,2.000000000e+00f},
    {14,3,10,4,-1.000000000e+00f},
    {14,3,5,4,2.000000000e+00f},
    {6,6,12,6,-1.000000000e+00f},
    {6,6,6,3,2.000000000e+00f},
    {12,9,6,3,2.000000000e+00f},
    {8,8,8,10,-1.000000000e+00f},
    {12,8,4,5,2.000000000e+00f},
    {8,13,4,5,2.000000000e+00f},
    {7,4,4,16,-1.000000000e+00f},
    {7,12,4,8,2.000000000e+00f},
    {8,8,9,4,-1.000000000e+00f},
    {8,10,9,2,2.000000000e+00f},
    {5,2,14,9,-1.000000000e+00f},
    {5,5,14,3,3.000000000e+00f},
    {3,16,19,8,-1.000000000e+00f},
    {3,20,19,4,2.000000000e+00f},
    {0,0,10,8,-1.000000000e+00f},
    {5,0,5,8,2.000000000e+00f},
    {5,2,16,18,-1.000000000e+00f},
    {5,2,8,18,2.000000000e+00f},
    {0,11,24,11,-1.000000000e+00f},
    {8,11,8,11,3.000000000e+00f},
    {3,3,18,5,-1.000000000e+00f},
    {3,3,9,5,2.000000000e+00f},
    {1,16,18,3,-1.000000000e+00f},
    {1,17,18,1,3.000000000e+00f},
    {5,17,18,3,-1.000000000e+00f},
    {5,18,18,1,3.000000000e+00f},
    {1,13,9,6,-1.000000000e+00f},
    {1,15,9,2,3.000000000e+00f},
    {1,9,23,10,-1.000000000e+00f},
    {1,14,23,5,2.000000000e+00f},
    {3,7,18,3,-1.000000000e+00f},
    {3,8,18,1,3.000000000e+00f},
    {6,8,12,3,-1.000000000e+00f},
    {6,8,6,3,2.000000000e+00f},
    {6,2,3,22,-1.000000000e+00f},
    {7,2,1,22,3.000000000e+00f},
    {14,17,10,6,-1.000000000e+00f},
    {14,19,10,2,3.000000000e+00f},
    {1,18,10,6,-1.000000000e+00f},
    {1,20,10,2,3.000000000e+00f},
    {11,3,6,12,-1.000000000e+00f},
    {13,3,2,12,3.000000000e+00f},
    {10,6,4,9,-1.000000000e+00f},
    {12,6,2,9,2.000000000e+00f},
    {11,0,6,9,-1.000000000e+00f},
    {13,0,2,9,3.000000000e+00f},
    {7,0,6,9,-1.000000000e+00f},
    {9,0,2,9,3.000000000e+00f},
    {12,10,9,6,-1.000000000e+00f},
    {15,10,3,6,3.000000000e+00f},
    {2,11,6,9,-1.000000000e+00f},
    {5,11,3,9,2.000000000e+00f},
    {14,5,3,19,-1.000000000e+00f},
    {15,5,1,19,3.000000000e+00f},
    {6,6,9,6,-1.000000000e+00f},
    {6,8,9,2,3.000000000e+00f},
    {14,5,3,19,-1.000000000e+00f},
    {15,5,1,19,3.000000000e+00f},
    {0,3,6,9,-1.000000000e+00f},
    {0,6,6,3,3.000000000e+00f},
    {5,21,18,3,-1.000000000e+00f},
    {5,22,18,1,3.000000000e+00f},
    {1,10,18,4,-1.000000000e+00f},
    {7,10,6,4,3.000000000e+00f},
    {13,4,8,10,-1.000000000e+00f},
    {17,4,4,5,2.000000000e+00f},
    {13,9,4,5,2.000000000e+00f},
    {7,8,9,6,-1.000000000e+00f},
    {10,8,3,6,3.000000000e+00f},
    {12,9,9,8,-1.000000000e+00f},
    {15,9,3,8,3.000000000e+00f},
    {0,6,5,12,-1.000000000e+00f},
    {0,10,5,4,3.000000000e+00f},
    {7,6,14,6,-1.000000000e+00f},
    {14,6,7,3,2.000000000e+00f},
    {7,9,7,3,2.000000000e+00f},
    {7,5,3,19,-1.000000000e+00f},
    {8,5,1,19,3.000000000e+00f},
    {8,4,15,20,-1.000000000e+00f},
    {13,4,5,20,3.000000000e+00f},
    {1,4,15,20,-1.000000000e+00f},
    {6,4,5,20,3.000000000e+00f},
    {13,10,6,6,-1.000000000e+00f},
    {13,10,3,6,2.000000000e+00f},
    {5,10,6,6,-1.000000000e+00f},
    {8,10,3,6,2.000000000e+00f},
    {14,2,6,14,-1.000000000e+00f},
    {17,2,3,7,2.000000000e+00f},
    {14,9,3,7,2.000000000e+00f},
    {4,2,6,14,-1.000000000e+00f},
    {4,2,3,7,2.000000000e+00f},
    {7,9,3,7,2.000000000e+00f},
    {12,4,6,7,-1.000000000e+00f},
    {12,4,3,7,2.000000000e+00f},
    {9,4,6,9,-1.000000000e+00f},
    {11,4,2,9,3.000000000e+00f},
    {11,4,8,10,-1.000000000e+00f},
    {11,4,4,10,2.000000000e+00f},
    {5,4,8,10,-1.000000000e+00f},
    {9,4,4,10,2.000000000e+00f},
    {8,18,10,6,-1.000000000e+00f},
    {8,20,10,2,3.000000000e+00f},
    {1,18,21,6,-1.000000000e+00f},
    {1,20,21,2,3.000000000e+00f},
    {9,2,12,6,-1.000000000e+00f},
    {9,2,6,6,2.000000000e+00f},
    {3,2,12,6,-1.000000000e+00f},
    {9,2,6,6,2.000000000e+00f},
    {12,5,12,6,-1.000000000e+00f},
    {18,5,6,3,2.000000000e+00f},
    {12,8,6,3,2.000000000e+00f},
    {8,8,6,9,-1.000000000e+00f},
    {8,11,6,3,3.000000000e+00f},
    {2,7,20,6,-1.000000000e+00f},
    {2,9,20,2,3.000000000e+00f},
    {0,5,12,6,-1.000000000e+00f},
    {0,5,6,3,2.000000000e+00f},
    {6,8,6,3,2.000000000e+00f},
    {14,14,8,10,-1.000000000e+00f},
    {18,14,4,5,2.000000000e+00f},
    {14,19,4,5,2.000000000e+00f},
    {2,14,8,10,-1.000000000e+00f},
    {2,14,4,5,2.000000000e+00f},
    {6,19,4,5,2.000000000e+00f},
    {2,11,20,13,-1.000000000e+00f},
    {2,11,10,13,2.000000000e+00f},
    {6,9,12,5,-1.000000000e+00f},
    {12,9,6,5,2.000000000e+00f},
    {5,6,16,6,-1.000000000e+00f},
    {13,6,8,3,2.000000000e+00f},
    {5,9,8,3,2.000000000e+00f},
    {1,19,9,4,-1.000000000e+00f},
    {1,21,9,2,2.000000000e+00f},
    {7,5,12,5,-1.000000000e+00f},
    {11,5,4,5,3.000000000e+00f},
    {3,5,14,12,-1.000000000e+00f},
    {3,5,7,6,2.000000000e+00f},
    {10,11,7,6,2.000000000e+00f},
    {9,4,9,6,-1.000000000e+00f},
    {12,4,3,6,3.000000000e+00f},
    {2,6,19,3,-1.000000000e+00f},
    {2,7,19,1,3.000000000e+00f},
    {18,10,6,9,-1.000000000e+00f},
    {18,13,6,3,3.000000000e+00f},
    {3,7,18,2,-1.000000000e+00f},
    {3,8,18,1,2.000000000e+00f},
    {20,2,4,18,-1.000000000e+00f},
    {22,2,2,9,2.000000000e+00f},
    {20,11,2,9,2.000000000e+00f},
    {2,18,20,3,-1.000000000e+00f},
    {2,19,20,1,3.000000000e+00f},
    {1,9,22,3,-1.000000000e+00f},
    {1,10,22,1,3.000000000e+00f},
    {0,2,4,18,-1.000000000e+00f},
    {0,2,2,9,2.000000000e+00f},
    {2,11,2,9,2.000000000e+00f},
    {19,0,4,23,-1.000000000e+00f},
    {19,0,2,23,2.000000000e+00f},
    {0,3,6,19,-1.000000000e+00f},
    {3,3,3,19,2.000000000e+00f},
    {18,2,6,9,-1.000000000e+00f},
    {20,2,2,9,3.000000000e+00f},
    {0,5,10,6,-1.000000000e+00f},
    {0,7,10,2,3.000000000e+00f},
    {7,0,12,12,-1.000000000e+00f},
    {13,0,6,6,2.000000000e+00f},
    {7,6,6,6,2.000000000e+00f},
    {0,3,24,6,-1.000000000e+00f},
    {0,3,12,3,2.000000000e+00f},
    {12,6,12,3,2.000000000e+00f},
    {10,14,4,10,-1.000000000e+00f},
    {10,19,4,5,2.000000000e+00f},
    {8,9,4,15,-1.000000000e+00f},
    {8,14,4,5,3.000000000e+00f},
    {4,11,17,6,-1.000000000e+00f},
    {4,14,17,3,2.000000000e+00f},
    {2,5,18,8,-1.000000000e+00f},
    {2,5,9,4,2.000000000e+00f},
    {11,9,9,4,2.000000000e+00f},
    {7,6,14,6,-1.000000000e+00f},
    {14,6,7,3,2.000000000e+00f},
    {7,9,7,3,2.000000000e+00f},
    {3,6,14,6,-1.000000000e+00f},
    {3,6,7,3,2.000000000e+00f},
    {10,9,7,3,2.000000000e+00f},
    {16,5,3,18,-1.000000000e+00f},
    {17,5,1,18,3.000000000e+00f},
    {5,5,3,18,-1.000000000e+00f},
    {6,5,1,18,3.000000000e+00f},
    {10,10,14,4,-1.000000000e+00f},
    {10,12,14,2,2.000000000e+00f},
    {4,10,9,4,-1.000000000e+00f},
    {4,12,9,2,2.000000000e+00f},
    {2,0,18,9,-1.000000000e+00f},
    {2,3,18,3,3.000000000e+00f},
    {6,3,12,8,-1.000000000e+00f},
    {10,3,4,8,3.000000000e+00f},
    {1,1,8,5,-1.000000000e+00f},
    {5,1,4,5,2.000000000e+00f},
    {12,7,7,8,-1.000000000e+00f},
    {12,11,7,4,2.000000000e+00f},
    {0,12,22,4,-1.000000000e+00f},
    {0,14,22,2,2.000000000e+00f},
    {15,6,4,15,-1.000000000e+00f},
    {15,11,4,5,3.000000000e+00f},
    {5,7,7,8,-1.000000000e+00f},
    {5,11,7,4,2.000000000e+00f},
    {8,18,9,4,-1.000000000e+00f},
    {8,20,9,2,2.000000000e+00f},
    {1,2,22,4,-1.000000000e+00f},
    {1,4,22,2,2.000000000e+00f},
    {17,3,6,17,-1.000000000e+00f},
    {19,3,2,17,3.000000000e+00f},
    {8,2,8,18,-1.000000000e+00f},
    {8,11,8,9,2.000000000e+00f},
    {17,0,6,12,-1.000000000e+00f},
    {20,0,3,6,2.000000000e+00f},
    {17,6,3,6,2.000000000e+00f},
    {7,0,6,9,-1.000000000e+00f},
    {9,0,2,9,3.000000000e+00f},
    {15,5,9,12,-1.000000000e+00f},
    {15,11,9,6,2.000000000e+00f},
    {2,22,18,2,-1.000000000e+00f},
    {2,23,18,1,2.000000000e+00f},
    {10,10,12,6,-1.000000000e+00f},
    {16,10,6,3,2.000000000e+00f},
    {10,13,6,3,2.000000000e+00f},
    {0,1,4,11,-1.000000000e+00f},
    {2,1,2,11,2.000000000e+00f},
    {20,0,4,10,-1.000000000e+00f},
    {20,0,2,10,2.000000000e+00f},
    {1,3,6,17,-1.000000000e+00f},
    {3,3,2,17,3.000000000e+00f},
    {15,15,9,6,-1.000000000e+00f},
    {15,17,9,2,3.000000000e+00f},
    {0,13,8,9,-1.000000000e+00f},
    {0,16,8,3,3.000000000e+00f},
    {16,8,6,12,-1.000000000e+00f},
    {16,12,6,4,3.000000000e+00f},
    {2,8,6,12,-1.000000000e+00f},
    {2,12,6,4,3.000000000e+00f},
    {10,2,4,15,-1.000000000e+00f},
    {10,7,4,5,3.000000000e+00f},
    {1,5,19,3,-1.000000000e+00f},
    {1,6,19,1,3.000000000e+00f},
    {11,8,9,7,-1.000000000e+00f},
    {14,8,3,7,3.000000000e+00f},
    {3,8,12,9,-1.000000000e+00f},
    {3,11,12,3,3.000000000e+00f},
    {3,6,18,3,-1.000000000e+00f},
    {3,7,18,1,3.000000000e+00f},
    {10,0,4,12,-1.000000000e+00f},
    {10,6,4,6,2.000000000e+00f},
    {3,9,18,14,-1.000000000e+00f},
    {3,9,9,14,2.000000000e+00f},
    {0,0,4,9,-1.000000000e+00f},
    {2,0,2,9,2.000000000e+00f},
    {12,5,4,18,-1.000000000e+00f},
    {12,5,2,18,2.000000000e+00f},
    {8,5,4,18,-1.000000000e+00f},
    {10,5,2,18,2.000000000e+00f},
    {10,5,6,10,-1.000000000e+00f},
    {12,5,2,10,3.000000000e+00f},
    {9,4,4,11,-1.000000000e+00f},
    {11,4,2,11,2.000000000e+00f},
    {4,16,18,3,-1.000000000e+00f},
    {4,17,18,1,3.000000000e+00f},
    {0,16,20,3,-1.000000000e+00f},
    {0,17,20,1,3.000000000e+00f},
    {9,9,6,12,-1.000000000e+00f},
    {9,13,6,4,3.000000000e+00f},
    {8,13,8,8,-1.000000000e+00f},
    {8,17,8,4,2.000000000e+00f},
    {13,10,3,12,-1.000000000e+00f},
    {13,16,3,6,2.000000000e+00f},
    {5,9,14,14,-1.000000000e+00f},
    {5,9,7,7,2.000000000e+00f},
    {12,16,7,7,2.000000000e+00f},
    {0,0,24,10,-1.000000000e+00f},
    {12,0,12,5,2.000000000e+00f},
    {0,5,12,5,2.000000000e+00f},
    {1,11,18,2,-1.000000000e+00f},
    {1,12,18,1,2.000000000e+00f},
    {19,5,5,12,-1.000000000e+00f},
    {19,9,5,4,3.000000000e+00f},
    {0,5,5,12,-1.000000000e+00f},
    {0,9,5,4,3.000000000e+00f},
    {16,6,8,18,-1.000000000e+00f},
    {20,6,4,9,2.000000000e+00f},
    {16,15,4,9,2.000000000e+00f},
    {0,6,8,18,-1.000000000e+00f},
    {0,6,4,9,2.000000000e+00f},
    {4,15,4,9,2.000000000e+00f},
    {12,5,12,12,-1.000000000e+00f},
    {18,5,6,6,2.000000000e+00f},
    {12,11,6,6,2.000000000e+00f},
    {7,6,6,9,-1.000000000e+00f},
    {9,6,2,9,3.000000000e+00f},
    {9,13,6,11,-1.000000000e+00f},
    {11,13,2,11,3.000000000e+00f},
    {0,5,12,12,-1.000000000e+00f},
    {0,5,6,6,2.000000000e+00f},
    {6,11,6,6,2.000000000e+00f},
    {1,2,23,3,-1.000000000e+00f},
    {1,3,23,1,3.000000000e+00f},
    {1,15,19,3,-1.000000000e+00f},
    {1,16,19,1,3.000000000e+00f},
    {13,17,11,4,-1.000000000e+00f},
    {13,19,11,2,2.000000000e+00f},
    {0,13,8,5,-1.000000000e+00f},
    {4,13,4,5,2.000000000e+00f},
    {12,10,10,4,-1.000000000e+00f},
    {12,10,5,4,2.000000000e+00f},
    {4,6,9,9,-1.000000000e+00f},
    {4,9,9,3,3.000000000e+00f},
    {15,14,9,6,-1.000000000e+00f},
    {15,16,9,2,3.000000000e+00f},
    {1,12,9,6,-1.000000000e+00f},
    {1,14,9,2,3.000000000e+00f},
    {3,10,20,8,-1.000000000e+00f},
    {13,10,10,4,2.000000000e+00f},
    {3,14,10,4,2.000000000e+00f},
    {2,0,9,18,-1.000000000e+00f},
    {5,0,3,18,3.000000000e+00f},
    {13,11,9,10,-1.000000000e+00f},
    {16,11,3,10,3.000000000e+00f},
    {1,2,8,5,-1.000000000e+00f},
    {5,2,4,5,2.000000000e+00f},
    {3,4,21,6,-1.000000000e+00f},
    {10,4,7,6,3.000000000e+00f},
    {7,0,10,14,-1.000000000e+00f},
    {7,0,5,7,2.000000000e+00f},
    {12,7,5,7,2.000000000e+00f},
    {12,17,12,4,-1.000000000e+00f},
    {12,19,12,2,2.000000000e+00f},
    {0,6,23,4,-1.000000000e+00f},
    {0,8,23,2,2.000000000e+00f},
    {13,10,8,10,-1.000000000e+00f},
    {17,10,4,5,2.000000000e+00f},
    {13,15,4,5,2.000000000e+00f},
    {0,16,18,3,-1.000000000e+00f},
    {0,17,18,1,3.000000000e+00f},
    {15,16,9,4,-1.000000000e+00f},
    {15,18,9,2,2.000000000e+00f},
    {0,16,9,4,-1.000000000e+00f},
    {0,18,9,2,2.000000000e+00f},
    {13,11,6,6,-1.000000000e+00f},
    {13,11,3,6,2.000000000e+00f},
    {5,11,6,6,-1.000000000e+00f},
    {8,11,3,6,2.000000000e+00f},
    {0,3,24,6,-1.000000000e+00f},
    {12,3,12,3,2.000000000e+00f},
    {0,6,12,3,2.000000000e+00f},
    {2,4,18,3,-1.000000000e+00f},
    {2,5,18,1,3.000000000e+00f},
    {0,0,24,4,-1.000000000e+00f},
    {12,0,12,2,2.000000000e+00f},
    {0,2,12,2,2.000000000e+00f},
    {1,16,18,3,-1.000000000e+00f},
    {1,17,18,1,3.000000000e+00f},
    {15,15,9,6,-1.000000000e+00f},
    {15,17,9,2,3.000000000e+00f},
    {0,15,9,6,-1.000000000e+00f},
    {0,17,9,2,3.000000000e+00f},
    {6,17,18,3,-1.000000000e+00f},
    {6,18,18,1,3.000000000e+00f},
    {8,8,6,10,-1.000000000e+00f},
    {10,8,2,10,3.000000000e+00f},
    {10,6,6,9,-1.000000000e+00f},
    {12,6,2,9,3.000000000e+00f},
    {8,8,5,8,-1.000000000e+00f},
    {8,12,5,4,2.000000000e+00f},
    {12,8,6,8,-1.000000000e+00f},
    {12,12,6,4,2.000000000e+00f},
    {6,5,6,11,-1.000000000e+00f},
    {8,5,2,11,3.000000000e+00f},
    {13,6,8,9,-1.000000000e+00f},
    {13,9,8,3,3.000000000e+00f},
    {1,7,21,6,-1.000000000e+00f},
    {1,9,21,2,3.000000000e+00f},
    {15,5,3,12,-1.000000000e+00f},
    {15,11,3,6,2.000000000e+00f},
    {6,9,11,12,-1.000000000e+00f},
    {6,13,11,4,3.000000000e+00f},
    {13,8,10,8,-1.000000000e+00f},
    {18,8,5,4,2.000000000e+00f},
    {13,12,5,4,2.000000000e+00f},
    {5,8,12,3,-1.000000000e+00f},
    {11,8,6,3,2.000000000e+00f},
    {6,11,18,4,-1.000000000e+00f},
    {12,11,6,4,3.000000000e+00f},
    {0,0,22,22,-1.000000000e+00f},
    {0,11,22,11,2.000000000e+00f},
    {11,2,6,8,-1.000000000e+00f},
    {11,6,6,4,2.000000000e+00f},
    {9,0,6,9,-1.000000000e+00f},
    {11,0,2,9,3.000000000e+00f},
    {10,0,6,9,-1.000000000e+00f},
    {12,0,2,9,3.000000000e+00f},
    {8,3,6,14,-1.000000000e+00f},
    {8,3,3,7,2.000000000e+00f},
    {11,10,3,7,2.000000000e+00f},
    {3,10,18,8,-1.000000000e+00f},
    {9,10,6,8,3.000000000e+00f},
    {10,0,3,14,-1.000000000e+00f},
    {10,7,3,7,2.000000000e+00f},
    {4,3,16,20,-1.000000000e+00f},
    {4,13,16,10,2.000000000e+00f},
    {9,4,6,10,-1.000000000e+00f},
    {11,4,2,10,3.000000000e+00f},
    {5,0,16,4,-1.000000000e+00f},
    {5,2,16,2,2.000000000e+00f},
    {2,5,18,4,-1.000000000e+00f},
    {8,5,6,4,3.000000000e+00f},
    {13,0,6,9,-1.000000000e+00f},
    {15,0,2,9,3.000000000e+00f},
    {8,4,8,5,-1.000000000e+00f},
    {12,4,4,5,2.000000000e+00f},
    {12,10,10,4,-1.000000000e+00f},
    {12,10,5,4,2.000000000e+00f},
    {2,10,10,4,-1.000000000e+00f},
    {7,10,5,4,2.000000000e+00f},
    {7,11,12,5,-1.000000000e+00f},
    {11,11,4,5,3.000000000e+00f},
    {3,10,8,10,-1.000000000e+00f},
    {3,10,4,5,2.000000000e+00f},
    {7,15,4,5,2.000000000e+00f},
    {11,12,9,8,-1.000000000e+00f},
    {14,12,3,8,3.000000000e+00f},
    {0,21,24,3,-1.000000000e+00f},
    {8,21,8,3,3.000000000e+00f},
    {3,20,18,4,-1.000000000e+00f},
    {9,20,6,4,3.000000000e+00f},
    {1,15,9,6,-1.000000000e+00f},
    {1,17,9,2,3.000000000e+00f},
    {11,17,10,4,-1.000000000e+00f},
    {11,19,10,2,2.000000000e+00f},
    {9,12,4,12,-1.000000000e+00f},
    {9,18,4,6,2.000000000e+00f},
    {9,6,9,6,-1.000000000e+00f},
    {12,6,3,6,3.000000000e+00f},
    {1,13,6,9,-1.000000000e+00f},
    {1,16,6,3,3.000000000e+00f},
    {6,16,12,4,-1.000000000e+00f},
    {6,18,12,2,2.000000000e+00f},
    {1,5,20,3,-1.000000000e+00f},
    {1,6,20,1,3.000000000e+00f},
    {8,1,9,9,-1.000000000e+00f},
    {8,4,9,3,3.000000000e+00f},
    {2,19,9,4,-1.000000000e+00f},
    {2,21,9,2,2.000000000e+00f},
    {11,1,4,18,-1.000000000e+00f},
    {11,7,4,6,3.000000000e+00f},
    {7,2,8,12,-1.000000000e+00f},
    {7,2,4,6,2.000000000e+00f},
    {11,8,4,6,2.000000000e+00f},
    {11,10,9,8,-1.000000000e+00f},
    {14,10,3,8,3.000000000e+00f},
    {5,11,12,5,-1.000000000e+00f},
    {9,11,4,5,3.000000000e+00f},
    {11,9,9,6,-1.000000000e+00f},
    {14,9,3,6,3.000000000e+00f},
    {5,10,6,9,-1.000000000e+00f},
    {7,10,2,9,3.000000000e+00f},
    {4,7,5,12,-1.000000000e+00f},
    {4,11,5,4,3.000000000e+00f},
    {2,0,21,6,-1.000000000e+00f},
    {9,0,7,6,3.000000000e+00f},
    {7,6,10,6,-1.000000000e+00f},
    {7,8,10,2,3.000000000e+00f},
    {9,0,6,15,-1.000000000e+00f},
    {11,0,2,15,3.000000000e+00f},
    {2,2,18,2,-1.000000000e+00f},
    {2,3,18,1,2.000000000e+00f},
    {8,17,8,6,-1.000000000e+00f},
    {8,20,8,3,2.000000000e+00f},
    {3,0,18,2,-1.000000000e+00f},
    {3,1,18,1,2.000000000e+00f},
    {8,0,9,6,-1.000000000e+00f},
    {11,0,3,6,3.000000000e+00f},
    {0,17,18,3,-1.000000000e+00f},
    {0,18,18,1,3.000000000e+00f},
    {6,7,12,5,-1.000000000e+00f},
    {10,7,4,5,3.000000000e+00f},
    {0,3,6,9,-1.000000000e+00f},
    {2,3,2,9,3.000000000e+00f},
    {20,2,4,9,-1.000000000e+00f},
    {20,2,2,9,2.000000000e+00f},
    {0,2,4,9,-1.000000000e+00f},
    {2,2,2,9,2.000000000e+00f},
    {0,1,24,4,-1.000000000e+00f},
    {12,1,12,2,2.000000000e+00f},
    {0,3,12,2,2.000000000e+00f},
    {0,16,9,6,-1.000000000e+00f},
    {0,18,9,2,3.000000000e+00f},
    {14,13,9,6,-1.000000000e+00f},
    {14,15,9,2,3.000000000e+00f},
    {0,15,19,3,-1.000000000e+00f},
    {0,16,19,1,3.000000000e+00f},
    {1,5,22,12,-1.000000000e+00f},
    {12,5,11,6,2.000000000e+00f},
    {1,11,11,6,2.000000000e+00f},
    {5,13,6,6,-1.000000000e+00f},
    {8,13,3,6,2.000000000e+00f},
    {4,2,20,3,-1.000000000e+00f},
    {4,3,20,1,3.000000000e+00f},
    {8,14,6,10,-1.000000000e+00f},
    {10,14,2,10,3.000000000e+00f},
    {6,12,16,6,-1.000000000e+00f},
    {14,12,8,3,2.000000000e+00f},
    {6,15,8,3,2.000000000e+00f},
    {2,13,8,9,-1.000000000e+00f},
    {2,16,8,3,3.000000000e+00f},
    {11,8,6,14,-1.000000000e+00f},
    {14,8,3,7,2.000000000e+00f},
    {11,15,3,7,2.000000000e+00f},
    {2,12,16,6,-1.000000000e+00f},
    {2,12,8,3,2.000000000e+00f},
    {10,15,8,3,2.000000000e+00f},
    {5,16,16,8,-1.000000000e+00f},
    {5,20,16,4,2.000000000e+00f},
    {9,1,4,12,-1.000000000e+00f},
    {9,7,4,6,2.000000000e+00f},
    {8,2,8,10,-1.000000000e+00f},
    {12,2,4,5,2.000000000e+00f},
    {8,7,4,5,2.000000000e+00f},
    {6,6,12,6,-1.000000000e+00f},
    {6,6,6,3,2.000000000e+00f},
    {12,9,6,3,2.000000000e+00f},
    {10,7,6,9,-1.000000000e+00f},
    {12,7,2,9,3.000000000e+00f},
    {0,0,8,12,-1.000000000e+00f},
    {0,0,4,6,2.000000000e+00f},
    {4,6,4,6,2.000000000e+00f},
    {18,8,6,9,-1.000000000e+00f},
    {18,11,6,3,3.000000000e+00f},
    {2,12,6,6,-1.000000000e+00f},
    {5,12,3,6,2.000000000e+00f},
    {3,21,21,3,-1.000000000e+00f},
    {10,21,7,3,3.000000000e+00f},
    {2,0,16,6,-1.000000000e+00f},
    {2,3,16,3,2.000000000e+00f},
    {13,6,7,6,-1.000000000e+00f},
    {13,9,7,3,2.000000000e+00f},
    {6,4,4,14,-1.000000000e+00f},
    {6,11,4,7,2.000000000e+00f},
    {9,7,6,9,-1.000000000e+00f},
    {11,7,2,9,3.000000000e+00f},
    {7,8,6,14,-1.000000000e+00f},
    {7,8,3,7,2.000000000e+00f},
    {10,15,3,7,2.000000000e+00f},
    {18,8,4,16,-1.000000000e+00f},
    {18,16,4,8,2.000000000e+00f},
    {9,14,6,10,-1.000000000e+00f},
    {11,14,2,10,3.000000000e+00f},
    {6,11,12,5,-1.000000000e+00f},
    {10,11,4,5,3.000000000e+00f},
    {0,12,23,3,-1.000000000e+00f},
    {0,13,23,1,3.000000000e+00f},
    {13,0,6,12,-1.000000000e+00f},
    {15,0,2,12,3.000000000e+00f},
    {0,10,12,5,-1.000000000e+00f},
    {4,10,4,5,3.000000000e+00f},
    {13,2,10,4,-1.000000000e+00f},
    {13,4,10,2,2.000000000e+00f},
    {5,0,6,12,-1.000000000e+00f},
    {7,0,2,12,3.000000000e+00f},
    {11,6,9,6,-1.000000000e+00f},
    {14,6,3,6,3.000000000e+00f},
    {4,6,9,6,-1.000000000e+00f},
    {7,6,3,6,3.000000000e+00f},
    {6,11,18,13,-1.000000000e+00f},
    {12,11,6,13,3.000000000e+00f},
    {0,11,18,13,-1.000000000e+00f},
    {6,11,6,13,3.000000000e+00f},
    {12,16,12,6,-1.000000000e+00f},
    {16,16,4,6,3.000000000e+00f},
    {0,6,21,3,-1.000000000e+00f},
    {0,7,21,1,3.000000000e+00f},
    {12,16,12,6,-1.000000000e+00f},
    {16,16,4,6,3.000000000e+00f},
    {5,7,6,14,-1.000000000e+00f},
    {5,14,6,7,2.000000000e+00f},
    {5,10,19,2,-1.000000000e+00f},
    {5,11,19,1,2.000000000e+00f},
    {5,4,14,4,-1.000000000e+00f},
    {5,6,14,2,2.000000000e+00f},
    {3,18,18,4,-1.000000000e+00f},
    {9,18,6,4,3.000000000e+00f},
    {7,0,4,9,-1.000000000e+00f},
    {9,0,2,9,2.000000000e+00f},
    {13,3,11,4,-1.000000000e+00f},
    {13,5,11,2,2.000000000e+00f},
    {2,0,9,6,-1.000000000e+00f},
    {5,0,3,6,3.000000000e+00f},
    {19,1,4,23,-1.000000000e+00f},
    {19,1,2,23,2.000000000e+00f},
    {1,1,4,23,-1.000000000e+00f},
    {3,1,2,23,2.000000000e+00f},
    {5,16,18,3,-1.000000000e+00f},
    {5,17,18,1,3.000000000e+00f},
    {0,3,11,4,-1.000000000e+00f},
    {0,5,11,2,2.000000000e+00f},
    {2,16,20,3,-1.000000000e+00f},
    {2,17,20,1,3.000000000e+00f},
    {5,3,13,4,-1.000000000e+00f},
    {5,5,13,2,2.000000000e+00f},
    {1,9,22,15,-1.000000000e+00f},
    {1,9,11,15,2.000000000e+00f},
    {3,4,14,3,-1.000000000e+00f},
    {10,4,7,3,2.000000000e+00f},
    {8,7,10,4,-1.000000000e+00f},
    {8,7,5,4,2.000000000e+00f},
    {6,7,10,4,-1.000000000e+00f},
    {11,7,5,4,2.000000000e+00f},
    {10,4,6,9,-1.000000000e+00f},
    {12,4,2,9,3.000000000e+00f},
    {1,12,9,6,-1.000000000e+00f},
    {4,12,3,6,3.000000000e+00f},
    {8,3,8,10,-1.000000000e+00f},
    {12,3,4,5,2.000000000e+00f},
    {8,8,4,5,2.000000000e+00f},
    {3,6,16,6,-1.000000000e+00f},
    {3,6,8,3,2.000000000e+00f},
    {11,9,8,3,2.000000000e+00f},
    {5,6,14,6,-1.000000000e+00f},
    {5,9,14,3,2.000000000e+00f},
    {4,3,9,6,-1.000000000e+00f},
    {4,5,9,2,3.000000000e+00f},
    {6,3,18,2,-1.000000000e+00f},
    {6,4,18,1,2.000000000e+00f},
    {7,6,9,6,-1.000000000e+00f},
    {10,6,3,6,3.000000000e+00f},
    {0,1,24,3,-1.000000000e+00f},
    {0,2,24,1,3.000000000e+00f},
    {0,17,10,6,-1.000000000e+00f},
    {0,19,10,2,3.000000000e+00f},
    {3,18,18,3,-1.000000000e+00f},
    {3,19,18,1,3.000000000e+00f},
    {2,5,6,16,-1.000000000e+00f},
    {2,5,3,8,2.000000000e+00f},
    {5,13,3,8,2.000000000e+00f},
    {7,6,11,6,-1.000000000e+00f},
    {7,8,11,2,3.000000000e+00f},
    {5,2,12,22,-1.000000000e+00f},
    {5,13,12,11,2.000000000e+00f},
    {10,7,4,10,-1.000000000e+00f},
    {10,12,4,5,2.000000000e+00f},
    {9,0,4,18,-1.000000000e+00f},
    {9,6,4,6,3.000000000e+00f},
    {18,8,6,9,-1.000000000e+00f},
    {18,11,6,3,3.000000000e+00f},
    {4,7,15,10,-1.000000000e+00f},
    {9,7,5,10,3.000000000e+00f},
    {10,5,6,9,-1.000000000e+00f},
    {12,5,2,9,3.000000000e+00f},
    {9,9,6,10,-1.000000000e+00f},
    {11,9,2,10,3.000000000e+00f},
    {11,14,6,10,-1.000000000e+00f},
    {13,14,2,10,3.000000000e+00f},
    {7,14,6,10,-1.000000000e+00f},
    {9,14,2,10,3.000000000e+00f},
    {4,8,16,9,-1.000000000e+00f},
    {4,11,16,3,3.000000000e+00f},
    {2,11,20,3,-1.000000000e+00f},
    {2,12,20,1,3.000000000e+00f},
    {13,0,4,13,-1.000000000e+00f},
    {13,0,2,13,2.000000000e+00f},
    {7,0,4,13,-1.000000000e+00f},
    {9,0,2,13,2.000000000e+00f},
    {3,1,18,7,-1.000000000e+00f},
    {9,1,6,7,3.000000000e+00f},
    {1,11,6,9,-1.000000000e+00f},
    {1,14,6,3,3.000000000e+00f},
    {8,18,9,6,-1.000000000e+00f},
    {8,20,9,2,3.000000000e+00f},
    {3,9,15,6,-1.000000000e+00f},
    {3,11,15,2,3.000000000e+00f},
    {5,10,19,2,-1.000000000e+00f},
    {5,11,19,1,2.000000000e+00f},
    {8,6,7,16,-1.000000000e+00f},
    {8,14,7,8,2.000000000e+00f},
    {9,14,9,6,-1.000000000e+00f},
    {9,16,9,2,3.000000000e+00f},
    {0,7,8,12,-1.000000000e+00f},
    {0,11,8,4,3.000000000e+00f},
    {6,4,18,3,-1.000000000e+00f},
    {6,5,18,1,3.000000000e+00f},
    {0,16,12,6,-1.000000000e+00f},
    {4,16,4,6,3.000000000e+00f},
    {13,13,9,4,-1.000000000e+00f},
    {13,15,9,2,2.000000000e+00f},
    {5,8,14,14,-1.000000000e+00f},
    {5,8,7,7,2.000000000e+00f},
    {12,15,7,7,2.000000000e+00f},
    {1,16,22,6,-1.000000000e+00f},
    {12,16,11,3,2.000000000e+00f},
    {1,19,11,3,2.000000000e+00f},
    {9,0,6,9,-1.000000000e+00f},
    {11,0,2,9,3.000000000e+00f},
    {9,5,10,10,-1.000000000e+00f},
    {14,5,5,5,2.000000000e+00f},
    {9,10,5,5,2.000000000e+00f},
    {5,5,10,10,-1.000000000e+00f},
    {5,5,5,5,2.000000000e+00f},
    {10,10,5,5,2.000000000e+00f},
    {4,6,16,6,-1.000000000e+00f},
    {12,6,8,3,2.000000000e+00f},
    {4,9,8,3,2.000000000e+00f},
    {0,7,6,9,-1.000000000e+00f},
    {0,10,6,3,3.000000000e+00f},
    {16,10,8,14,-1.000000000e+00f},
    {20,10,4,7,2.000000000e+00f},
    {16,17,4,7,2.000000000e+00f},
    {9,12,6,12,-1.000000000e+00f},
    {9,18,6,6,2.000000000e+00f},
    {8,10,8,12,-1.000000000e+00f},
    {12,10,4,6,2.000000000e+00f},
    {8,16,4,6,2.000000000e+00f},
    {8,0,4,9,-1.000000000e+00f},
    {10,0,2,9,2.000000000e+00f},
    {10,4,8,16,-1.000000000e+00f},
    {14,4,4,8,2.000000000e+00f},
    {10,12,4,8,2.000000000e+00f},
    {7,10,10,6,-1.000000000e+00f},
    {7,12,10,2,3.000000000e+00f},
    {5,6,14,14,-1.000000000e+00f},
    {12,6,7,7,2.000000000e+00f},
    {5,13,7,7,2.000000000e+00f},
    {2,11,20,2,-1.000000000e+00f},
    {2,12,20,1,2.000000000e+00f},
    {18,8,4,16,-1.000000000e+00f},
    {18,16,4,8,2.000000000e+00f},
    {1,11,12,10,-1.000000000e+00f},
    {1,11,6,5,2.000000000e+00f},
    {7,16,6,5,2.000000000e+00f},
    {6,9,12,4,-1.000000000e+00f},
    {6,11,12,2,2.000000000e+00f},
    {9,12,6,7,-1.000000000e+00f},
    {12,12,3,7,2.000000000e+00f},
    {10,4,8,16,-1.000000000e+00f},
    {14,4,4,8,2.000000000e+00f},
    {10,12,4,8,2.000000000e+00f},
    {6,4,8,16,-1.000000000e+00f},
    {6,4,4,8,2.000000000e+00f},
    {10,12,4,8,2.000000000e+00f},
    {8,9,9,6,-1.000000000e+00f},
    {11,9,3,6,3.000000000e+00f},
    {1,5,16,12,-1.000000000e+00f},
    {1,5,8,6,2.000000000e+00f},
    {9,11,8,6,2.000000000e+00f},
    {9,9,6,8,-1.000000000e+00f},
    {9,9,3,8,2.000000000e+00f},
    {6,0,3,18,-1.000000000e+00f},
    {7,0,1,18,3.000000000e+00f},
    {17,9,5,14,-1.000000000e+00f},
    {17,16,5,7,2.000000000e+00f},
    {2,9,5,14,-1.000000000e+00f},
    {2,16,5,7,2.000000000e+00f},
    {7,4,10,6,-1.000000000e+00f},
    {7,7,10,3,2.000000000e+00f},
    {1,3,23,18,-1.000000000e+00f},
    {1,9,23,6,3.000000000e+00f},
    {1,1,21,3,-1.000000000e+00f},
    {8,1,7,3,3.000000000e+00f},
    {9,6,6,9,-1.000000000e+00f},
    {11,6,2,9,3.000000000e+00f},
    {3,18,12,6,-1.000000000e+00f},
    {3,18,6,3,2.000000000e+00f},
    {9,21,6,3,2.000000000e+00f},
    {16,8,8,16,-1.000000000e+00f},
    {20,8,4,8,2.000000000e+00f},
    {16,16,4,8,2.000000000e+00f},
    {0,19,24,4,-1.000000000e+00f},
    {8,19,8,4,3.000000000e+00f},
    {16,8,8,16,-1.000000000e+00f},
    {20,8,4,8,2.000000000e+00f},
    {16,16,4,8,2.000000000e+00f},
    {0,8,8,16,-1.000000000e+00f},
    {0,8,4,8,2.000000000e+00f},
    {4,16,4,8,2.000000000e+00f},
    {8,12,8,10,-1.000000000e+00f},
    {8,17,8,5,2.000000000e+00f},
    {5,7,5,8,-1.000000000e+00f},
    {5,11,5,4,2.000000000e+00f},
    {4,1,19,2,-1.000000000e+00f},
    {4,2,19,1,2.000000000e+00f},
    {0,12,24,9,-1.000000000e+00f},
    {8,12,8,9,3.000000000e+00f},
    {6,0,13,8,-1.000000000e+00f},
    {6,4,13,4,2.000000000e+00f},
    {0,0,24,3,-1.000000000e+00f},
    {0,1,24,1,3.000000000e+00f},
    {20,3,4,11,-1.000000000e+00f},
    {20,3,2,11,2.000000000e+00f},
    {8,6,6,9,-1.000000000e+00f},
    {10,6,2,9,3.000000000e+00f},
    {6,11,12,8,-1.000000000e+00f},
    {12,11,6,4,2.000000000e+00f},
    {6,15,6,4,2.000000000e+00f},
    {0,8,12,6,-1.000000000e+00f},
    {0,8,6,3,2.000000000e+00f},
    {6,11,6,3,2.000000000e+00f},
    {6,17,18,3,-1.000000000e+00f},
    {6,18,18,1,3.000000000e+00f},
    {0,14,9,6,-1.000000000e+00f},
    {0,16,9,2,3.000000000e+00f},
    {20,3,4,9,-1.000000000e+00f},
    {20,3,2,9,2.000000000e+00f},
    {0,3,4,9,-1.000000000e+00f},
    {2,3,2,9,2.000000000e+00f},
    {15,0,9,19,-1.000000000e+00f},
    {18,0,3,19,3.000000000e+00f},
    {0,0,9,19,-1.000000000e+00f},
    {3,0,3,19,3.000000000e+00f},
    {13,11,6,8,-1.000000000e+00f},
    {13,11,3,8,2.000000000e+00f},
    {5,11,6,8,-1.000000000e+00f},
    {8,11,3,8,2.000000000e+00f},
    {5,11,19,3,-1.000000000e+00f},
    {5,12,19,1,3.000000000e+00f},
    {3,20,18,4,-1.000000000e+00f},
    {9,20,6,4,3.000000000e+00f},
    {6,6,16,6,-1.000000000e+00f},
    {6,8,16,2,3.000000000e+00f},
    {6,0,9,6,-1.000000000e+00f},
    {9,0,3,6,3.000000000e+00f},
    {10,3,4,14,-1.000000000e+00f},
    {10,10,4,7,2.000000000e+00f},
    {1,5,15,12,-1.000000000e+00f},
    {1,11,15,6,2.000000000e+00f},
    {11,12,8,5,-1.000000000e+00f},
    {11,12,4,5,2.000000000e+00f},
    {5,0,6,9,-1.000000000e+00f},
    {7,0,2,9,3.000000000e+00f},
    {12,0,6,9,-1.000000000e+00f},
    {14,0,2,9,3.000000000e+00f},
    {5,5,12,8,-1.000000000e+00f},
    {5,5,6,4,2.000000000e+00f},
    {11,9,6,4,2.000000000e+00f},
    {13,12,11,6,-1.000000000e+00f},
    {13,14,11,2,3.000000000e+00f},
    {0,13,21,3,-1.000000000e+00f},
    {0,14,21,1,3.000000000e+00f},
    {8,1,8,12,-1.000000000e+00f},
    {12,1,4,6,2.000000000e+00f},
    {8,7,4,6,2.000000000e+00f},
    {1,0,6,12,-1.000000000e+00f},
    {1,0,3,6,2.000000000e+00f},
    {4,6,3,6,2.000000000e+00f},
    {2,2,21,2,-1.000000000e+00f},
    {2,3,21,1,2.000000000e+00f},
    {2,2,19,3,-1.000000000e+00f},
    {2,3,19,1,3.000000000e+00f},
    {17,10,6,14,-1.000000000e+00f},
    {20,10,3,7,2.000000000e+00f},
    {17,17,3,7,2.000000000e+00f},
    {1,10,6,14,-1.000000000e+00f},
    {1,10,3,7,2.000000000e+00f},
    {4,17,3,7,2.000000000e+00f},
    {7,6,14,14,-1.000000000e+00f},
    {14,6,7,7,2.000000000e+00f},
    {7,13,7,7,2.000000000e+00f},
    {0,12,9,6,-1.000000000e+00f},
    {0,14,9,2,3.000000000e+00f},
    {15,14,8,9,-1.000000000e+00f},
    {15,17,8,3,3.000000000e+00f},
    {1,1,22,4,-1.000000000e+00f},
    {1,1,11,2,2.000000000e+00f},
    {12,3,11,2,2.000000000e+00f},
    {9,11,9,6,-1.000000000e+00f},
    {9,13,9,2,3.000000000e+00f},
    {0,15,18,3,-1.000000000e+00f},
    {0,16,18,1,3.000000000e+00f},
    {16,14,7,9,-1.000000000e+00f},
    {16,17,7,3,3.000000000e+00f},
    {4,3,16,4,-1.000000000e+00f},
    {12,3,8,4,2.000000000e+00f},
    {7,6,12,5,-1.000000000e+00f},
    {7,6,6,5,2.000000000e+00f},
    {9,6,4,9,-1.000000000e+00f},
    {11,6,2,9,2.000000000e+00f},
    {12,1,4,10,-1.000000000e+00f},
    {12,1,2,10,2.000000000e+00f},
    {8,1,4,10,-1.000000000e+00f},
    {10,1,2,10,2.000000000e+00f},
    {15,15,6,9,-1.000000000e+00f},
    {15,18,6,3,3.000000000e+00f},
    {3,15,6,9,-1.000000000e+00f},
    {3,18,6,3,3.000000000e+00f},
    {15,1,3,19,-1.000000000e+00f},
    {16,1,1,19,3.000000000e+00f},
    {1,3,6,9,-1.000000000e+00f},
    {3,3,2,9,3.000000000e+00f},
    {15,0,3,19,-1.000000000e+00f},
    {16,0,1,19,3.000000000e+00f},
    {6,3,12,4,-1.000000000e+00f},
    {12,3,6,4,2.000000000e+00f},
    {10,5,4,9,-1.000000000e+00f},
    {10,5,2,9,2.000000000e+00f},
    {6,0,3,19,-1.000000000e+00f},
    {7,0,1,19,3.000000000e+00f},
    {11,1,3,12,-1.000000000e+00f},
    {11,7,3,6,2.000000000e+00f},
    {6,7,10,5,-1.000000000e+00f},
    {11,7,5,5,2.000000000e+00f},
    {11,3,3,18,-1.000000000e+00f},
    {12,3,1,18,3.000000000e+00f},
    {9,3,6,12,-1.000000000e+00f},
    {11,3,2,12,3.000000000e+00f},
    {3,7,19,3,-1.000000000e+00f},
    {3,8,19,1,3.000000000e+00f},
    {2,7,18,3,-1.000000000e+00f},
    {2,8,18,1,3.000000000e+00f},
    {3,13,18,4,-1.000000000e+00f},
    {12,13,9,2,2.000000000e+00f},
    {3,15,9,2,2.000000000e+00f},
    {3,5,6,9,-1.000000000e+00f},
    {5,5,2,9,3.000000000e+00f},
    {4,1,20,4,-1.000000000e+00f},
    {14,1,10,2,2.000000000e+00f},
    {4,3,10,2,2.000000000e+00f},
    {0,1,20,4,-1.000000000e+00f},
    {0,1,10,2,2.000000000e+00f},
    {10,3,10,2,2.000000000e+00f},
    {10,15,6,6,-1.000000000e+00f},
    {10,15,3,6,2.000000000e+00f},
    {0,2,24,8,-1.000000000e+00f},
    {8,2,8,8,3.000000000e+00f},
    {5,5,18,3,-1.000000000e+00f},
    {5,6,18,1,3.000000000e+00f},
    {8,15,6,6,-1.000000000e+00f},
    {11,15,3,6,2.000000000e+00f},
    {11,12,8,5,-1.000000000e+00f},
    {11,12,4,5,2.000000000e+00f},
    {5,12,8,5,-1.000000000e+00f},
    {9,12,4,5,2.000000000e+00f},
    {5,0,14,6,-1.000000000e+00f},
    {5,2,14,2,3.000000000e+00f},
    {10,2,4,15,-1.000000000e+00f},
    {10,7,4,5,3.000000000e+00f},
    {10,7,5,12,-1.000000000e+00f},
    {10,11,5,4,3.000000000e+00f},
    {7,9,8,14,-1.000000000e+00f},
    {7,9,4,7,2.000000000e+00f},
    {11,16,4,7,2.000000000e+00f},
    {1,5,22,6,-1.000000000e+00f},
    {12,5,11,3,2.000000000e+00f},
    {1,8,11,3,2.000000000e+00f},
    {0,5,6,6,-1.000000000e+00f},
    {0,8,6,3,2.000000000e+00f},
    {12,17,9,4,-1.000000000e+00f},
    {12,19,9,2,2.000000000e+00f},
    {2,18,19,3,-1.000000000e+00f},
    {2,19,19,1,3.000000000e+00f},
    {12,17,9,4,-1.000000000e+00f},
    {12,19,9,2,2.000000000e+00f},
    {1,17,18,3,-1.000000000e+00f},
    {1,18,18,1,3.000000000e+00f},
    {12,17,9,4,-1.000000000e+00f},
    {12,19,9,2,2.000000000e+00f},
    {0,0,24,3,-1.000000000e+00f},
    {0,1,24,1,3.000000000e+00f},
    {5,0,14,4,-1.000000000e+00f},
    {5,2,14,2,2.000000000e+00f},
    {6,14,9,6,-1.000000000e+00f},
    {6,16,9,2,3.000000000e+00f},
    {14,13,6,9,-1.000000000e+00f},
    {14,16,6,3,3.000000000e+00f},
    {5,20,13,4,-1.000000000e+00f},
    {5,22,13,2,2.000000000e+00f},
    {9,9,6,12,-1.000000000e+00f},
    {9,13,6,4,3.000000000e+00f},
    {1,10,21,3,-1.000000000e+00f},
    {8,10,7,3,3.000000000e+00f},
    {8,8,9,6,-1.000000000e+00f},
    {11,8,3,6,3.000000000e+00f},
    {3,10,9,7,-1.000000000e+00f},
    {6,10,3,7,3.000000000e+00f},
    {12,10,10,8,-1.000000000e+00f},
    {17,10,5,4,2.000000000e+00f},
    {12,14,5,4,2.000000000e+00f},
    {0,15,24,3,-1.000000000e+00f},
    {8,15,8,3,3.000000000e+00f},
    {8,5,9,6,-1.000000000e+00f},
    {8,7,9,2,3.000000000e+00f},
    {4,13,6,9,-1.000000000e+00f},
    {4,16,6,3,3.000000000e+00f},
    {12,17,9,4,-1.000000000e+00f},
    {12,19,9,2,2.000000000e+00f},
    {9,12,6,6,-1.000000000e+00f},
    {9,15,6,3,2.000000000e+00f},
    {9,9,14,10,-1.000000000e+00f},
    {16,9,7,5,2.000000000e+00f},
    {9,14,7,5,2.000000000e+00f},
    {1,9,14,10,-1.000000000e+00f},
    {1,9,7,5,2.000000000e+00f},
    {8,14,7,5,2.000000000e+00f},
    {8,7,9,17,-1.000000000e+00f},
    {11,7,3,17,3.000000000e+00f},
    {3,4,6,20,-1.000000000e+00f},
    {3,4,3,10,2.000000000e+00f},
    {6,14,3,10,2.000000000e+00f},
    {7,8,10,4,-1.000000000e+00f},
    {7,8,5,4,2.000000000e+00f},
    {10,7,4,9,-1.000000000e+00f},
    {12,7,2,9,2.000000000e+00f},
    {10,15,6,9,-1.000000000e+00f},
    {12,15,2,9,3.000000000e+00f},
    {3,8,6,16,-1.000000000e+00f},
    {3,8,3,8,2.000000000e+00f},
    {6,16,3,8,2.000000000e+00f},
    {12,17,9,4,-1.000000000e+00f},
    {12,19,9,2,2.000000000e+00f},
    {3,17,9,4,-1.000000000e+00f},
    {3,19,9,2,2.000000000e+00f},
    {10,1,9,6,-1.000000000e+00f},
    {13,1,3,6,3.000000000e+00f},
    {5,7,4,10,-1.000000000e+00f},
    {5,12,4,5,2.000000000e+00f},
    {7,5,12,6,-1.000000000e+00f},
    {11,5,4,6,3.000000000e+00f},
    {6,4,9,8,-1.000000000e+00f},
    {9,4,3,8,3.000000000e+00f},
    {12,16,10,8,-1.000000000e+00f},
    {17,16,5,4,2.000000000e+00f},
    {12,20,5,4,2.000000000e+00f},
    {2,16,10,8,-1.000000000e+00f},
    {2,16,5,4,2.000000000e+00f},
    {7,20,5,4,2.000000000e+00f},
    {0,0,24,4,-1.000000000e+00f},
    {12,0,12,2,2.000000000e+00f},
    {0,2,12,2,2.000000000e+00f},
    {0,6,9,6,-1.000000000e+00f},
    {0,8,9,2,3.000000000e+00f},
    {0,4,24,6,-1.000000000e+00f},
    {12,4,12,3,2.000000000e+00f},
    {0,7,12,3,2.000000000e+00f},
    {5,0,11,4,-1.000000000e+00f},
    {5,2,11,2,2.000000000e+00f},
    {1,1,22,4,-1.000000000e+00f},
    {12,1,11,2,2.000000000e+00f},
    {1,3,11,2,2.000000000e+00f},
    {9,6,6,18,-1.000000000e+00f},
    {9,15,6,9,2.000000000e+00f},
    {2,9,20,4,-1.000000000e+00f},
    {2,11,20,2,2.000000000e+00f},
    {5,2,14,14,-1.000000000e+00f},
    {5,9,14,7,2.000000000e+00f},
    {4,2,16,6,-1.000000000e+00f},
    {4,5,16,3,2.000000000e+00f},
    {2,3,19,3,-1.000000000e+00f},
    {2,4,19,1,3.000000000e+00f},
    {7,1,10,4,-1.000000000e+00f},
    {7,3,10,2,2.000000000e+00f},
    {0,9,4,15,-1.000000000e+00f},
    {0,14,4,5,3.000000000e+00f},
    {2,10,21,3,-1.000000000e+00f},
    {2,11,21,1,3.000000000e+00f},
    {3,0,6,6,-1.000000000e+00f},
    {6,0,3,6,2.000000000e+00f},
    {6,4,14,9,-1.000000000e+00f},
    {6,7,14,3,3.000000000e+00f},
    {9,1,6,9,-1.000000000e+00f},
    {11,1,2,9,3.000000000e+00f},
    {15,8,9,9,-1.000000000e+00f},
    {15,11,9,3,3.000000000e+00f},
    {8,0,4,21,-1.000000000e+00f},
    {8,7,4,7,3.000000000e+00f},
    {3,22,19,2,-1.000000000e+00f},
    {3,23,19,1,2.000000000e+00f},
    {2,15,20,3,-1.000000000e+00f},
    {2,16,20,1,3.000000000e+00f},
    {19,0,4,13,-1.000000000e+00f},
    {19,0,2,13,2.000000000e+00f},
    {1,7,8,8,-1.000000000e+00f},
    {1,11,8,4,2.000000000e+00f},
    {14,14,6,9,-1.000000000e+00f},
    {14,17,6,3,3.000000000e+00f},
    {4,14,6,9,-1.000000000e+00f},
    {4,17,6,3,3.000000000e+00f},
    {14,5,4,10,-1.000000000e+00f},
    {14,5,2,10,2.000000000e+00f},
    {6,5,4,10,-1.000000000e+00f},
    {8,5,2,10,2.000000000e+00f},
    {14,5,6,6,-1.000000000e+00f},
    {14,8,6,3,2.000000000e+00f},
    {4,5,6,6,-1.000000000e+00f},
    {4,8,6,3,2.000000000e+00f},
    {0,2,24,21,-1.000000000e+00f},
    {8,2,8,21,3.000000000e+00f},
    {1,2,6,13,-1.000000000e+00f},
    {3,2,2,13,3.000000000e+00f},
    {20,0,4,21,-1.000000000e+00f},
    {20,0,2,21,2.000000000e+00f},
    {0,4,4,20,-1.000000000e+00f},
    {2,4,2,20,2.000000000e+00f},
    {8,16,9,6,-1.000000000e+00f},
    {8,18,9,2,3.000000000e+00f},
    {7,0,6,9,-1.000000000e+00f},
    {9,0,2,9,3.000000000e+00f},
    {16,12,7,9,-1.000000000e+00f},
    {16,15,7,3,3.000000000e+00f},
    {5,21,14,3,-1.000000000e+00f},
    {12,21,7,3,2.000000000e+00f},
    {11,5,6,9,-1.000000000e+00f},
    {11,5,3,9,2.000000000e+00f},
    {10,5,4,10,-1.000000000e+00f},
    {12,5,2,10,2.000000000e+00f},
    {10,6,6,9,-1.000000000e+00f},
    {12,6,2,9,3.000000000e+00f},
    {7,5,6,9,-1.000000000e+00f},
    {10,5,3,9,2.000000000e+00f},
    {14,14,10,4,-1.000000000e+00f},
    {14,16,10,2,2.000000000e+00f},
    {5,5,14,14,-1.000000000e+00f},
    {5,5,7,7,2.000000000e+00f},
    {12,12,7,7,2.000000000e+00f},
    {12,8,12,6,-1.000000000e+00f},
    {18,8,6,3,2.000000000e+00f},
    {12,11,6,3,2.000000000e+00f},
    {6,6,12,12,-1.000000000e+00f},
    {6,6,6,6,2.000000000e+00f},
    {12,12,6,6,2.000000000e+00f},
    {11,13,6,10,-1.000000000e+00f},
    {13,13,2,10,3.000000000e+00f},
    {1,10,20,8,-1.000000000e+00f},
    {1,10,10,4,2.000000000e+00f},
    {11,14,10,4,2.000000000e+00f},
    {15,13,9,6,-1.000000000e+00f},
    {15,15,9,2,3.000000000e+00f},
    {9,0,6,9,-1.000000000e+00f},
    {9,3,6,3,3.000000000e+00f},
    {10,1,5,14,-1.000000000e+00f},
    {10,8,5,7,2.000000000e+00f},
    {3,4,16,6,-1.000000000e+00f},
    {3,6,16,2,3.000000000e+00f},
    {16,3,8,9,-1.000000000e+00f},
    {16,6,8,3,3.000000000e+00f},
    {7,13,6,10,-1.000000000e+00f},
    {9,13,2,10,3.000000000e+00f},
    {15,13,9,6,-1.000000000e+00f},
    {15,15,9,2,3.000000000e+00f},
    {0,13,9,6,-1.000000000e+00f},
    {0,15,9,2,3.000000000e+00f},
    {13,16,9,6,-1.000000000e+00f},
    {13,18,9,2,3.000000000e+00f},
    {2,16,9,6,-1.000000000e+00f},
    {2,18,9,2,3.000000000e+00f},
    {5,16,18,3,-1.000000000e+00f},
    {5,17,18,1,3.000000000e+00f},
    {1,16,18,3,-1.000000000e+00f},
    {1,17,18,1,3.000000000e+00f},
    {5,0,18,3,-1.000000000e+00f},
    {5,1,18,1,3.000000000e+00f},
    {1,1,19,2,-1.000000000e+00f},
    {1,2,19,1,2.000000000e+00f},
    {14,2,6,11,-1.000000000e+00f},
    {16,2,2,11,3.000000000e+00f},
    {4,15,15,6,-1.000000000e+00f},
    {9,15,5,6,3.000000000e+00f},
    {14,2,6,11,-1.000000000e+00f},
    {16,2,2,11,3.000000000e+00f},
    {4,2,6,11,-1.000000000e+00f},
    {6,2,2,11,3.000000000e+00f},
    {18,2,6,9,-1.000000000e+00f},
    {18,5,6,3,3.000000000e+00f},
    {1,2,22,4,-1.000000000e+00f},
    {1,2,11,2,2.000000000e+00f},
    {12,4,11,2,2.000000000e+00f},
    {2,0,21,12,-1.000000000e+00f},
    {9,0,7,12,3.000000000e+00f},
    {0,12,18,3,-1.000000000e+00f},
    {0,13,18,1,3.000000000e+00f},
    {12,2,6,9,-1.000000000e+00f},
    {14,2,2,9,3.000000000e+00f},
    {3,10,18,3,-1.000000000e+00f},
    {3,11,18,1,3.000000000e+00f},
    {16,3,8,9,-1.000000000e+00f},
    {16,6,8,3,3.000000000e+00f},
    {3,7,18,3,-1.000000000e+00f},
    {3,8,18,1,3.000000000e+00f},
    {9,11,6,9,-1.000000000e+00f},
    {11,11,2,9,3.000000000e+00f},
    {9,8,6,9,-1.000000000e+00f},
    {11,8,2,9,3.000000000e+00f},
    {15,0,2,18,-1.000000000e+00f},
    {15,0,1,18,2.000000000e+00f},
    {7,0,2,18,-1.000000000e+00f},
    {8,0,1,18,2.000000000e+00f},
    {17,3,7,9,-1.000000000e+00f},
    {17,6,7,3,3.000000000e+00f},
    {3,18,9,6,-1.000000000e+00f},
    {3,20,9,2,3.000000000e+00f},
    {3,18,21,3,-1.000000000e+00f},
    {3,19,21,1,3.000000000e+00f},
    {0,3,7,9,-1.000000000e+00f},
    {0,6,7,3,3.000000000e+00f},
    {2,7,22,3,-1.000000000e+00f},
    {2,8,22,1,3.000000000e+00f},
    {0,3,24,16,-1.000000000e+00f},
    {0,3,12,8,2.000000000e+00f},
    {12,11,12,8,2.000000000e+00f},
    {13,17,9,4,-1.000000000e+00f},
    {13,19,9,2,2.000000000e+00f},
    {5,5,12,8,-1.000000000e+00f},
    {5,5,6,4,2.000000000e+00f},
    {11,9,6,4,2.000000000e+00f},
    {5,6,14,6,-1.000000000e+00f},
    {12,6,7,3,2.000000000e+00f},
    {5,9,7,3,2.000000000e+00f},
    {5,16,14,6,-1.000000000e+00f},
    {5,16,7,3,2.000000000e+00f},
    {12,19,7,3,2.000000000e+00f},
    {18,2,6,9,-1.000000000e+00f},
    {18,5,6,3,3.000000000e+00f},
    {0,2,6,9,-1.000000000e+00f},
    {0,5,6,3,3.000000000e+00f},
    {3,4,20,10,-1.000000000e+00f},
    {13,4,10,5,2.000000000e+00f},
    {3,9,10,5,2.000000000e+00f},
    {2,13,9,8,-1.000000000e+00f},
    {5,13,3,8,3.000000000e+00f},
    {2,1,21,15,-1.000000000e+00f},
    {9,1,7,15,3.000000000e+00f},
    {5,12,14,8,-1.000000000e+00f},
    {12,12,7,8,2.000000000e+00f},
    {6,7,12,4,-1.000000000e+00f},
    {6,7,6,4,2.000000000e+00f},
    {6,5,9,6,-1.000000000e+00f},
    {9,5,3,6,3.000000000e+00f},
    {13,11,6,6,-1.000000000e+00f},
    {13,11,3,6,2.000000000e+00f},
    {5,11,6,6,-1.000000000e+00f},
    {8,11,3,6,2.000000000e+00f},
    {6,4,18,2,-1.000000000e+00f},
    {6,5,18,1,2.000000000e+00f},
    {0,2,6,11,-1.000000000e+00f},
    {2,2,2,11,3.000000000e+00f},
    {18,0,6,15,-1.000000000e+00f},
    {20,0,2,15,3.000000000e+00f},
    {0,0,6,13,-1.000000000e+00f},
    {2,0,2,13,3.000000000e+00f},
    {12,0,6,9,-1.000000000e+00f},
    {14,0,2,9,3.000000000e+00f},
    {6,0,6,9,-1.000000000e+00f},
    {8,0,2,9,3.000000000e+00f},
    {0,2,24,4,-1.000000000e+00f},
    {8,2,8,4,3.000000000e+00f},
    {3,13,18,4,-1.000000000e+00f},
    {12,13,9,4,2.000000000e+00f},
    {9,7,10,4,-1.000000000e+00f},
    {9,7,5,4,2.000000000e+00f},
    {5,8,12,3,-1.000000000e+00f},
    {11,8,6,3,2.000000000e+00f},
    {4,14,19,3,-1.000000000e+00f},
    {4,15,19,1,3.000000000e+00f},
    {10,0,4,20,-1.000000000e+00f},
    {10,10,4,10,2.000000000e+00f},
    {8,15,9,6,-1.000000000e+00f},
    {8,17,9,2,3.000000000e+00f},
    {2,9,15,4,-1.000000000e+00f},
    {7,9,5,4,3.000000000e+00f},
    {8,4,12,7,-1.000000000e+00f},
    {12,4,4,7,3.000000000e+00f},
    {0,10,6,9,-1.000000000e+00f},
    {0,13,6,3,3.000000000e+00f},
    {18,5,6,9,-1.000000000e+00f},
    {18,8,6,3,3.000000000e+00f},
    {0,18,16,6,-1.000000000e+00f},
    {0,18,8,3,2.000000000e+00f},
    {8,21,8,3,2.000000000e+00f},
    {9,18,14,6,-1.000000000e+00f},
    {16,18,7,3,2.000000000e+00f},
    {9,21,7,3,2.000000000e+00f},
    {1,20,20,4,-1.000000000e+00f},
    {1,20,10,2,2.000000000e+00f},
    {11,22,10,2,2.000000000e+00f},
    {2,8,20,6,-1.000000000e+00f},
    {12,8,10,3,2.000000000e+00f},
    {2,11,10,3,2.000000000e+00f},
    {7,8,6,9,-1.000000000e+00f},
    {9,8,2,9,3.000000000e+00f},
    {8,5,12,8,-1.000000000e+00f},
    {12,5,4,8,3.000000000e+00f},
    {4,5,12,8,-1.000000000e+00f},
    {8,5,4,8,3.000000000e+00f},
    {10,6,6,9,-1.000000000e+00f},
    {12,6,2,9,3.000000000e+00f},
    {2,0,6,16,-1.000000000e+00f},
    {4,0,2,16,3.000000000e+00f},
    {15,4,6,12,-1.000000000e+00f},
    {15,8,6,4,3.000000000e+00f},
    {3,4,6,12,-1.000000000e+00f},
    {3,8,6,4,3.000000000e+00f},
    {15,12,9,6,-1.000000000e+00f},
    {15,14,9,2,3.000000000e+00f},
    {4,0,15,22,-1.000000000e+00f},
    {4,11,15,11,2.000000000e+00f},
    {15,12,9,6,-1.000000000e+00f},
    {15,14,9,2,3.000000000e+00f},
    {0,12,9,6,-1.000000000e+00f},
    {0,14,9,2,3.000000000e+00f},
    {15,15,9,6,-1.000000000e+00f},
    {15,17,9,2,3.000000000e+00f},
    {0,15,9,6,-1.000000000e+00f},
    {0,17,9,2,3.000000000e+00f},
    {10,0,8,10,-1.000000000e+00f},
    {14,0,4,5,2.000000000e+00f},
    {10,5,4,5,2.000000000e+00f},
    {1,0,4,16,-1.000000000e+00f},
    {3,0,2,16,2.000000000e+00f},
    {7,6,10,6,-1.000000000e+00f},
    {7,8,10,2,3.000000000e+00f},
    {10,12,4,10,-1.000000000e+00f},
    {10,17,4,5,2.000000000e+00f},
    {8,4,10,6,-1.000000000e+00f},
    {8,6,10,2,3.000000000e+00f},
    {3,22,18,2,-1.000000000e+00f},
    {12,22,9,2,2.000000000e+00f},
    {7,7,11,6,-1.000000000e+00f},
    {7,9,11,2,3.000000000e+00f},
    {0,0,12,10,-1.000000000e+00f},
    {0,0,6,5,2.000000000e+00f},
    {6,5,6,5,2.000000000e+00f},
    {10,1,12,6,-1.000000000e+00f},
    {16,1,6,3,2.000000000e+00f},
    {10,4,6,3,2.000000000e+00f},
    {7,16,9,4,-1.000000000e+00f},
    {7,18,9,2,2.000000000e+00f},
    {5,7,15,16,-1.000000000e+00f},
    {10,7,5,16,3.000000000e+00f},
    {5,10,12,13,-1.000000000e+00f},
    {11,10,6,13,2.000000000e+00f},
    {6,2,12,6,-1.000000000e+00f},
    {12,2,6,3,2.000000000e+00f},
    {6,5,6,3,2.000000000e+00f},
    {3,9,12,9,-1.000000000e+00f},
    {3,12,12,3,3.000000000e+00f},
    {16,2,8,6,-1.000000000e+00f},
    {16,5,8,3,2.000000000e+00f},
    {0,2,8,6,-1.000000000e+00f},
    {0,5,8,3,2.000000000e+00f},
    {0,3,24,11,-1.000000000e+00f},
    {0,3,12,11,2.000000000e+00f},
    {0,13,8,10,-1.000000000e+00f},
    {0,13,4,5,2.000000000e+00f},
    {4,18,4,5,2.000000000e+00f},
    {10,14,4,10,-1.000000000e+00f},
    {10,19,4,5,2.000000000e+00f},
    {10,2,4,21,-1.000000000e+00f},
    {10,9,4,7,3.000000000e+00f},
    {4,4,15,9,-1.000000000e+00f},
    {4,7,15,3,3.000000000e+00f},
    {0,1,24,6,-1.000000000e+00f},
    {8,1,8,6,3.000000000e+00f},
    {9,6,5,16,-1.000000000e+00f},
    {9,14,5,8,2.000000000e+00f},
    {3,21,18,3,-1.000000000e+00f},
    {9,21,6,3,3.000000000e+00f},
    {6,5,3,12,-1.000000000e+00f},
    {6,11,3,6,2.000000000e+00f},
    {11,6,4,9,-1.000000000e+00f},
    {11,6,2,9,2.000000000e+00f},
    {5,6,9,8,-1.000000000e+00f},
    {8,6,3,8,3.000000000e+00f},
    {4,3,20,2,-1.000000000e+00f},
    {4,4,20,1,2.000000000e+00f},
    {2,10,18,3,-1.000000000e+00f},
    {8,10,6,3,3.000000000e+00f},
    {7,15,10,6,-1.000000000e+00f},
    {7,17,10,2,3.000000000e+00f},
    {1,4,4,18,-1.000000000e+00f},
    {1,4,2,9,2.000000000e+00f},
    {3,13,2,9,2.000000000e+00f},
    {13,0,6,9,-1.000000000e+00f},
    {15,0,2,9,3.000000000e+00f},
    {5,0,6,9,-1.000000000e+00f},
    {7,0,2,9,3.000000000e+00f},
    {11,0,6,9,-1.000000000e+00f},
    {13,0,2,9,3.000000000e+00f},
    {6,7,9,6,-1.000000000e+00f},
    {9,7,3,6,3.000000000e+00f},
    {3,0,18,2,-1.000000000e+00f},
    {3,1,18,1,2.000000000e+00f},
    {0,10,20,4,-1.000000000e+00f},
    {0,10,10,2,2.000000000e+00f},
    {10,12,10,2,2.000000000e+00f},
    {10,2,4,12,-1.000000000e+00f},
    {10,8,4,6,2.000000000e+00f},
    {6,5,6,12,-1.000000000e+00f},
    {6,5,3,6,2.000000000e+00f},
    {9,11,3,6,2.000000000e+00f},
    {6,0,18,22,-1.000000000e+00f},
    {15,0,9,11,2.000000000e+00f},
    {6,11,9,11,2.000000000e+00f},
    {0,0,18,22,-1.000000000e+00f},
    {0,0,9,11,2.000000000e+00f},
    {9,11,9,11,2.000000000e+00f},
    {18,2,6,11,-1.000000000e+00f},
    {20,2,2,11,3.000000000e+00f},
    {0,2,6,11,-1.000000000e+00f},
    {2,2,2,11,3.000000000e+00f},
    {11,0,6,9,-1.000000000e+00f},
    {13,0,2,9,3.000000000e+00f},
    {0,0,20,3,-1.000000000e+00f},
    {0,1,20,1,3.000000000e+00f},
    {2,2,20,2,-1.000000000e+00f},
    {2,3,20,1,2.000000000e+00f},
    {1,10,18,2,-1.000000000e+00f},
    {1,11,18,1,2.000000000e+00f},
    {18,7,6,9,-1.000000000e+00f},
    {18,10,6,3,3.000000000e+00f},
    {0,0,22,9,-1.000000000e+00f},
    {0,3,22,3,3.000000000e+00f},
    {17,3,6,9,-1.000000000e+00f},
    {17,6,6,3,3.000000000e+00f},
    {0,7,6,9,-1.000000000e+00f},
    {0,10,6,3,3.000000000e+00f},
    {0,6,24,6,-1.000000000e+00f},
    {0,8,24,2,3.000000000e+00f},
    {0,2,6,10,-1.000000000e+00f},
    {2,2,2,10,3.000000000e+00f},
    {10,6,6,9,-1.000000000e+00f},
    {12,6,2,9,3.000000000e+00f},
    {7,0,6,9,-1.000000000e+00f},
    {9,0,2,9,3.000000000e+00f},
    {15,0,6,9,-1.000000000e+00f},
    {17,0,2,9,3.000000000e+00f},
    {3,0,6,9,-1.000000000e+00f},
    {5,0,2,9,3.000000000e+00f},
    {15,17,9,6,-1.000000000e+00f},
    {15,19,9,2,3.000000000e+00f},
    {0,17,18,3,-1.000000000e+00f},
    {0,18,18,1,3.000000000e+00f},
    {15,14,9,6,-1.000000000e+00f},
    {15,16,9,2,3.000000000e+00f},
    {0,15,23,6,-1.000000000e+00f},
    {0,17,23,2,3.000000000e+00f},
    {5,15,18,3,-1.000000000e+00f},
    {5,16,18,1,3.000000000e+00f},
    {0,14,9,6,-1.000000000e+00f},
    {0,16,9,2,3.000000000e+00f},
    {9,8,8,10,-1.000000000e+00f},
    {13,8,4,5,2.000000000e+00f},
    {9,13,4,5,2.000000000e+00f},
    {3,7,15,6,-1.000000000e+00f},
    {8,7,5,6,3.000000000e+00f},
    {9,8,8,10,-1.000000000e+00f},
    {13,8,4,5,2.000000000e+00f},
    {9,13,4,5,2.000000000e+00f},
    {5,0,6,12,-1.000000000e+00f},
    {8,0,3,12,2.000000000e+00f},
    {9,8,8,10,-1.000000000e+00f},
    {13,8,4,5,2.000000000e+00f},
    {9,13,4,5,2.000000000e+00f},
    {8,5,6,9,-1.000000000e+00f},
    {10,5,2,9,3.000000000e+00f},
    {10,6,4,18,-1.000000000e+00f},
    {12,6,2,9,2.000000000e+00f},
    {10,15,2,9,2.000000000e+00f},
    {5,7,12,4,-1.000000000e+00f},
    {11,7,6,4,2.000000000e+00f},
    {9,8,8,10,-1.000000000e+00f},
    {13,8,4,5,2.000000000e+00f},
    {9,13,4,5,2.000000000e+00f},
    {7,8,8,10,-1.000000000e+00f},
    {7,8,4,5,2.000000000e+00f},
    {11,13,4,5,2.000000000e+00f},
    {11,10,6,14,-1.000000000e+00f},
    {14,10,3,7,2.000000000e+00f},
    {11,17,3,7,2.000000000e+00f},
    {9,5,6,19,-1.000000000e+00f},
    {12,5,3,19,2.000000000e+00f},
    {6,12,12,6,-1.000000000e+00f},
    {12,12,6,3,2.000000000e+00f},
    {6,15,6,3,2.000000000e+00f},
    {1,9,18,6,-1.000000000e+00f},
    {1,9,9,3,2.000000000e+00f},
    {10,12,9,3,2.000000000e+00f},
    {16,14,8,10,-1.000000000e+00f},
    {20,14,4,5,2.000000000e+00f},
    {16,19,4,5,2.000000000e+00f},
    {0,9,22,8,-1.000000000e+00f},
    {0,9,11,4,2.000000000e+00f},
    {11,13,11,4,2.000000000e+00f},
    {8,18,12,6,-1.000000000e+00f},
    {14,18,6,3,2.000000000e+00f},
    {8,21,6,3,2.000000000e+00f},
    {0,6,20,18,-1.000000000e+00f},
    {0,6,10,9,2.000000000e+00f},
    {10,15,10,9,2.000000000e+00f},
    {3,6,20,12,-1.000000000e+00f},
    {13,6,10,6,2.000000000e+00f},
    {3,12,10,6,2.000000000e+00f},
    {0,16,10,8,-1.000000000e+00f},
    {0,16,5,4,2.000000000e+00f},
    {5,20,5,4,2.000000000e+00f},
    {6,16,18,3,-1.000000000e+00f},
    {6,17,18,1,3.000000000e+00f},
    {0,11,19,3,-1.000000000e+00f},
    {0,12,19,1,3.000000000e+00f},
    {14,6,6,9,-1.000000000e+00f},
    {14,9,6,3,3.000000000e+00f},
    {1,7,22,4,-1.000000000e+00f},
    {1,7,11,2,2.000000000e+00f},
    {12,9,11,2,2.000000000e+00f},
    {13,6,7,12,-1.000000000e+00f},
    {13,10,7,4,3.000000000e+00f},
    {4,7,11,9,-1.000000000e+00f},
    {4,10,11,3,3.000000000e+00f},
    {12,10,10,8,-1.000000000e+00f},
    {17,10,5,4,2.000000000e+00f},
    {12,14,5,4,2.000000000e+00f},
    {2,12,9,7,-1.000000000e+00f},
    {5,12,3,7,3.000000000e+00f},
    {16,14,6,9,-1.000000000e+00f},
    {16,17,6,3,3.000000000e+00f},
    {3,12,6,12,-1.000000000e+00f},
    {3,16,6,4,3.000000000e+00f},
    {14,13,6,6,-1.000000000e+00f},
    {14,16,6,3,2.000000000e+00f},
    {8,0,6,9,-1.000000000e+00f},
    {10,0,2,9,3.000000000e+00f},
    {9,1,6,23,-1.000000000e+00f},
    {11,1,2,23,3.000000000e+00f},
    {0,16,9,6,-1.000000000e+00f},
    {0,18,9,2,3.000000000e+00f},
    {4,17,18,3,-1.000000000e+00f},
    {4,18,18,1,3.000000000e+00f},
    {5,2,13,14,-1.000000000e+00f},
    {5,9,13,7,2.000000000e+00f},
    {15,0,8,12,-1.000000000e+00f},
    {19,0,4,6,2.000000000e+00f},
    {15,6,4,6,2.000000000e+00f},
    {0,0,8,12,-1.000000000e+00f},
    {0,0,4,6,2.000000000e+00f},
    {4,6,4,6,2.000000000e+00f},
    {8,2,8,7,-1.000000000e+00f},
    {8,2,4,7,2.000000000e+00f},
    {1,1,6,9,-1.000000000e+00f},
    {3,1,2,9,3.000000000e+00f},
    {14,8,6,12,-1.000000000e+00f},
    {17,8,3,6,2.000000000e+00f},
    {14,14,3,6,2.000000000e+00f},
    {4,8,6,12,-1.000000000e+00f},
    {4,8,3,6,2.000000000e+00f},
    {7,14,3,6,2.000000000e+00f},
    {16,5,5,15,-1.000000000e+00f},
    {16,10,5,5,3.000000000e+00f},
    {3,5,5,15,-1.000000000e+00f},
    {3,10,5,5,3.000000000e+00f},
    {18,4,6,9,-1.000000000e+00f},
    {18,7,6,3,3.000000000e+00f},
    {1,7,6,15,-1.000000000e+00f},
    {1,12,6,5,3.000000000e+00f},
    {11,15,12,8,-1.000000000e+00f},
    {17,15,6,4,2.000000000e+00f},
    {11,19,6,4,2.000000000e+00f},
    {0,2,24,4,-1.000000000e+00f},
    {0,2,12,2,2.000000000e+00f},
    {12,4,12,2,2.000000000e+00f},
    {15,1,2,19,-1.000000000e+00f},
    {15,1,1,19,2.000000000e+00f},
    {7,1,2,19,-1.000000000e+00f},
    {8,1,1,19,2.000000000e+00f},
    {22,1,2,20,-1.000000000e+00f},
    {22,1,1,20,2.000000000e+00f},
    {0,1,2,20,-1.000000000e+00f},
    {1,1,1,20,2.000000000e+00f},
    {18,11,6,12,-1.000000000e+00f},
    {20,11,2,12,3.000000000e+00f},
    {0,11,6,12,-1.000000000e+00f},
    {2,11,2,12,3.000000000e+00f},
    {3,6,18,14,-1.000000000e+00f},
    {3,13,18,7,2.000000000e+00f},
    {6,10,7,8,-1.000000000e+00f},
    {6,14,7,4,2.000000000e+00f},
    {7,9,12,12,-1.000000000e+00f},
    {7,13,12,4,3.000000000e+00f},
    {2,18,18,5,-1.000000000e+00f},
    {11,18,9,5,2.000000000e+00f},
    {4,21,20,3,-1.000000000e+00f},
    {4,22,20,1,3.000000000e+00f},
    {9,12,6,12,-1.000000000e+00f},
    {9,12,3,6,2.000000000e+00f},
    {12,18,3,6,2.000000000e+00f},
    {4,6,18,3,-1.000000000e+00f},
    {4,7,18,1,3.000000000e+00f},
    {3,6,18,3,-1.000000000e+00f},
    {3,7,18,1,3.000000000e+00f},
    {18,4,6,9,-1.000000000e+00f},
    {18,7,6,3,3.000000000e+00f},
    {2,12,9,6,-1.000000000e+00f},
    {2,14,9,2,3.000000000e+00f},
    {4,14,18,4,-1.000000000e+00f},
    {13,14,9,2,2.000000000e+00f},
    {4,16,9,2,2.000000000e+00f},
    {7,7,6,14,-1.000000000e+00f},
    {7,7,3,7,2.000000000e+00f},
    {10,14,3,7,2.000000000e+00f},
    {7,13,12,6,-1.000000000e+00f},
    {13,13,6,3,2.000000000e+00f},
    {7,16,6,3,2.000000000e+00f},
    {6,7,12,9,-1.000000000e+00f},
    {10,7,4,9,3.000000000e+00f},
    {12,12,6,6,-1.000000000e+00f},
    {12,12,3,6,2.000000000e+00f},
    {0,2,4,10,-1.000000000e+00f},
    {0,7,4,5,2.000000000e+00f},
    {8,0,9,6,-1.000000000e+00f},
    {11,0,3,6,3.000000000e+00f},
    {2,9,12,6,-1.000000000e+00f},
    {2,12,12,3,2.000000000e+00f},
    {13,10,6,9,-1.000000000e+00f},
    {13,13,6,3,3.000000000e+00f},
    {5,10,6,9,-1.000000000e+00f},
    {5,13,6,3,3.000000000e+00f},
    {9,15,9,6,-1.000000000e+00f},
    {9,17,9,2,3.000000000e+00f},
    {5,16,12,6,-1.000000000e+00f},
    {5,19,12,3,2.000000000e+00f},
    {3,2,20,3,-1.000000000e+00f},
    {3,3,20,1,3.000000000e+00f},
    {2,5,12,6,-1.000000000e+00f},
    {6,5,4,6,3.000000000e+00f},
    {11,0,3,24,-1.000000000e+00f},
    {12,0,1,24,3.000000000e+00f},
    {3,16,15,4,-1.000000000e+00f},
    {8,16,5,4,3.000000000e+00f},
    {9,12,6,12,-1.000000000e+00f},
    {9,18,6,6,2.000000000e+00f},
    {1,15,12,8,-1.000000000e+00f},
    {1,15,6,4,2.000000000e+00f},
    {7,19,6,4,2.000000000e+00f},
    {15,10,8,14,-1.000000000e+00f},
    {19,10,4,7,2.000000000e+00f},
    {15,17,4,7,2.000000000e+00f},
    {1,9,8,14,-1.000000000e+00f},
    {1,9,4,7,2.000000000e+00f},
    {5,16,4,7,2.000000000e+00f},
    {9,11,9,10,-1.000000000e+00f},
    {9,16,9,5,2.000000000e+00f},
    {6,7,12,6,-1.000000000e+00f},
    {6,9,12,2,3.000000000e+00f},
    {10,15,6,9,-1.000000000e+00f},
    {12,15,2,9,3.000000000e+00f},
    {7,8,9,7,-1.000000000e+00f},
    {10,8,3,7,3.000000000e+00f},
    {10,4,8,10,-1.000000000e+00f},
    {14,4,4,5,2.000000000e+00f},
    {10,9,4,5,2.000000000e+00f},
    {4,6,6,9,-1.000000000e+00f},
    {4,9,6,3,3.000000000e+00f},
    {0,6,24,12,-1.000000000e+00f},
    {8,6,8,12,3.000000000e+00f},
    {3,7,6,14,-1.000000000e+00f},
    {6,7,3,14,2.000000000e+00f},
    {19,8,5,8,-1.000000000e+00f},
    {19,12,5,4,2.000000000e+00f},
    {0,8,5,8,-1.000000000e+00f},
    {0,12,5,4,2.000000000e+00f},
    {17,3,6,6,-1.000000000e+00f},
    {17,6,6,3,2.000000000e+00f},
    {1,3,6,6,-1.000000000e+00f},
    {1,6,6,3,2.000000000e+00f},
    {18,2,6,9,-1.000000000e+00f},
    {18,5,6,3,3.000000000e+00f},
    {0,2,6,9,-1.000000000e+00f},
    {0,5,6,3,3.000000000e+00f},
    {3,3,18,6,-1.000000000e+00f},
    {3,5,18,2,3.000000000e+00f},
    {2,3,9,6,-1.000000000e+00f},
    {2,5,9,2,3.000000000e+00f},
    {9,3,10,8,-1.000000000e+00f},
    {14,3,5,4,2.000000000e+00f},
    {9,7,5,4,2.000000000e+00f},
    {5,3,10,8,-1.000000000e+00f},
    {5,3,5,4,2.000000000e+00f},
    {10,7,5,4,2.000000000e+00f},
    {10,11,6,12,-1.000000000e+00f},
    {10,11,3,12,2.000000000e+00f},
    {8,11,6,11,-1.000000000e+00f},
    {11,11,3,11,2.000000000e+00f},
    {7,8,10,4,-1.000000000e+00f},
    {7,8,5,4,2.000000000e+00f},
    {9,6,6,7,-1.000000000e+00f},
    {12,6,3,7,2.000000000e+00f},
    {5,18,18,3,-1.000000000e+00f},
    {5,19,18,1,3.000000000e+00f},
    {8,4,6,9,-1.000000000e+00f},
    {10,4,2,9,3.000000000e+00f},
    {8,1,9,7,-1.000000000e+00f},
    {11,1,3,7,3.000000000e+00f},
    {6,11,6,6,-1.000000000e+00f},
    {9,11,3,6,2.000000000e+00f},
    {14,12,4,11,-1.000000000e+00f},
    {14,12,2,11,2.000000000e+00f},
    {6,12,4,11,-1.000000000e+00f},
    {8,12,2,11,2.000000000e+00f},
    {8,0,12,18,-1.000000000e+00f},
    {12,0,4,18,3.000000000e+00f},
    {2,12,10,5,-1.000000000e+00f},
    {7,12,5,5,2.000000000e+00f},
    {2,20,22,3,-1.000000000e+00f},
    {2,21,22,1,3.000000000e+00f},
    {0,4,2,20,-1.000000000e+00f},
    {1,4,1,20,2.000000000e+00f},
    {0,2,24,4,-1.000000000e+00f},
    {8,2,8,4,3.000000000e+00f},
    {7,8,10,4,-1.000000000e+00f},
    {7,10,10,2,2.000000000e+00f},
    {6,7,8,10,-1.000000000e+00f},
    {6,7,4,5,2.000000000e+00f},
    {10,12,4,5,2.000000000e+00f},
    {14,0,6,14,-1.000000000e+00f},
    {17,0,3,7,2.000000000e+00f},
    {14,7,3,7,2.000000000e+00f},
    {4,11,5,8,-1.000000000e+00f},
    {4,15,5,4,2.000000000e+00f},
    {2,0,20,9,-1.000000000e+00f},
    {2,3,20,3,3.000000000e+00f},
    {6,7,12,8,-1.000000000e+00f},
    {6,7,6,4,2.000000000e+00f},
    {12,11,6,4,2.000000000e+00f},
    {9,17,6,6,-1.000000000e+00f},
    {9,20,6,3,2.000000000e+00f},
    {7,10,10,4,-1.000000000e+00f},
    {7,12,10,2,2.000000000e+00f},
    {6,5,12,9,-1.000000000e+00f},
    {10,5,4,9,3.000000000e+00f},
    {5,11,6,8,-1.000000000e+00f},
    {8,11,3,8,2.000000000e+00f},
    {18,4,4,17,-1.000000000e+00f},
    {18,4,2,17,2.000000000e+00f},
    {0,0,6,6,-1.000000000e+00f},
    {3,0,3,6,2.000000000e+00f},
    {18,4,4,17,-1.000000000e+00f},
    {18,4,2,17,2.000000000e+00f},
    {2,4,4,17,-1.000000000e+00f},
    {4,4,2,17,2.000000000e+00f},
    {5,18,19,3,-1.000000000e+00f},
    {5,19,19,1,3.000000000e+00f},
    {11,0,2,18,-1.000000000e+00f},
    {11,9,2,9,2.000000000e+00f},
    {15,4,2,18,-1.000000000e+00f},
    {15,13,2,9,2.000000000e+00f},
    {7,4,2,18,-1.000000000e+00f},
    {7,13,2,9,2.000000000e+00f},
    {7,11,10,8,-1.000000000e+00f},
    {12,11,5,4,2.000000000e+00f},
    {7,15,5,4,2.000000000e+00f},
    {10,6,4,9,-1.000000000e+00f},
    {12,6,2,9,2.000000000e+00f},
    {10,0,6,9,-1.000000000e+00f},
    {12,0,2,9,3.000000000e+00f},
    {2,9,16,8,-1.000000000e+00f},
    {2,9,8,4,2.000000000e+00f},
    {10,13,8,4,2.000000000e+00f},
    {14,15,6,9,-1.000000000e+00f},
    {14,18,6,3,3.000000000e+00f},
    {8,7,6,9,-1.000000000e+00f},
    {10,7,2,9,3.000000000e+00f},
    {14,15,6,9,-1.000000000e+00f},
    {14,18,6,3,3.000000000e+00f},
    {3,12,12,6,-1.000000000e+00f},
    {3,14,12,2,3.000000000e+00f},
    {14,12,9,6,-1.000000000e+00f},
    {14,14,9,2,3.000000000e+00f},
    {1,12,9,6,-1.000000000e+00f},
    {1,14,9,2,3.000000000e+00f},
    {3,7,18,3,-1.000000000e+00f},
    {3,8,18,1,3.000000000e+00f},
    {1,7,22,6,-1.000000000e+00f},
    {1,9,22,2,3.000000000e+00f},
    {18,4,6,6,-1.000000000e+00f},
    {18,7,6,3,2.000000000e+00f},
    {0,4,6,6,-1.000000000e+00f},
    {0,7,6,3,2.000000000e+00f},
    {5,11,16,6,-1.000000000e+00f},
    {5,14,16,3,2.000000000e+00f},
    {6,16,9,4,-1.000000000e+00f},
    {6,18,9,2,2.000000000e+00f},
    {14,15,6,9,-1.000000000e+00f},
    {14,18,6,3,3.000000000e+00f},
    {4,15,6,9,-1.000000000e+00f},
    {4,18,6,3,3.000000000e+00f},
    {15,1,6,23,-1.000000000e+00f},
    {17,1,2,23,3.000000000e+00f},
    {0,21,24,3,-1.000000000e+00f},
    {8,21,8,3,3.000000000e+00f},
    {0,20,24,4,-1.000000000e+00f},
    {8,20,8,4,3.000000000e+00f},
    {3,1,6,23,-1.000000000e+00f},
    {5,1,2,23,3.000000000e+00f},
    {3,17,18,3,-1.000000000e+00f},
    {3,18,18,1,3.000000000e+00f},
    {0,16,18,3,-1.000000000e+00f},
    {0,17,18,1,3.000000000e+00f},
    {1,16,22,4,-1.000000000e+00f},
    {12,16,11,2,2.000000000e+00f},
    {1,18,11,2,2.000000000e+00f},
    {0,16,9,6,-1.000000000e+00f},
    {0,18,9,2,3.000000000e+00f},
    {2,10,21,3,-1.000000000e+00f},
    {9,10,7,3,3.000000000e+00f},
    {2,18,12,6,-1.000000000e+00f},
    {2,18,6,3,2.000000000e+00f},
    {8,21,6,3,2.000000000e+00f},
    {0,5,24,4,-1.000000000e+00f},
    {0,7,24,2,2.000000000e+00f},
    {10,2,4,15,-1.000000000e+00f},
    {10,7,4,5,3.000000000e+00f},
    {10,7,6,12,-1.000000000e+00f},
    {10,13,6,6,2.000000000e+00f},
    {6,6,6,9,-1.000000000e+00f},
    {8,6,2,9,3.000000000e+00f},
    {11,0,6,9,-1.000000000e+00f},
    {13,0,2,9,3.000000000e+00f},
    {9,7,6,9,-1.000000000e+00f},
    {11,7,2,9,3.000000000e+00f},
    {2,1,20,3,-1.000000000e+00f},
    {2,2,20,1,3.000000000e+00f},
    {1,18,12,6,-1.000000000e+00f},
    {1,18,6,3,2.000000000e+00f},
    {7,21,6,3,2.000000000e+00f},
    {13,2,4,13,-1.000000000e+00f},
    {13,2,2,13,2.000000000e+00f},
    {6,7,12,4,-1.000000000e+00f},
    {12,7,6,4,2.000000000e+00f},
    {10,1,4,13,-1.000000000e+00f},
    {10,1,2,13,2.000000000e+00f},
    {6,0,3,18,-1.000000000e+00f},
    {7,0,1,18,3.000000000e+00f},
    {14,3,10,5,-1.000000000e+00f},
    {14,3,5,5,2.000000000e+00f},
    {6,15,12,8,-1.000000000e+00f},
    {10,15,4,8,3.000000000e+00f},
    {9,10,6,9,-1.000000000e+00f},
    {11,10,2,9,3.000000000e+00f},
    {8,3,4,9,-1.000000000e+00f},
    {10,3,2,9,2.000000000e+00f},
    {17,0,6,14,-1.000000000e+00f},
    {20,0,3,7,2.000000000e+00f},
    {17,7,3,7,2.000000000e+00f},
    {1,0,6,14,-1.000000000e+00f},
    {1,0,3,7,2.000000000e+00f},
    {4,7,3,7,2.000000000e+00f},
    {14,0,6,16,-1.000000000e+00f},
    {17,0,3,8,2.000000000e+00f},
    {14,8,3,8,2.000000000e+00f},
    {7,4,4,10,-1.000000000e+00f},
    {9,4,2,10,2.000000000e+00f},
    {3,17,18,6,-1.000000000e+00f},
    {12,17,9,3,2.000000000e+00f},
    {3,20,9,3,2.000000000e+00f},
    {1,20,22,4,-1.000000000e+00f},
    {12,20,11,4,2.000000000e+00f},
    {14,3,10,5,-1.000000000e+00f},
    {14,3,5,5,2.000000000e+00f},
    {0,3,10,5,-1.000000000e+00f},
    {5,3,5,5,2.000000000e+00f},
    {12,6,12,16,-1.000000000e+00f},
    {16,6,4,16,3.000000000e+00f},
    {0,6,12,16,-1.000000000e+00f},
    {4,6,4,16,3.000000000e+00f},
    {10,9,5,15,-1.000000000e+00f},
    {10,14,5,5,3.000000000e+00f},
    {1,18,21,2,-1.000000000e+00f},
    {1,19,21,1,2.000000000e+00f},
    {15,0,9,6,-1.000000000e+00f},
    {15,2,9,2,3.000000000e+00f},
    {6,1,12,4,-1.000000000e+00f},
    {12,1,6,4,2.000000000e+00f},
    {6,0,12,12,-1.000000000e+00f},
    {12,0,6,6,2.000000000e+00f},
    {6,6,6,6,2.000000000e+00f},
    {8,10,8,12,-1.000000000e+00f},
    {8,10,4,6,2.000000000e+00f},
    {12,16,4,6,2.000000000e+00f},
    {14,16,10,8,-1.000000000e+00f},
    {19,16,5,4,2.000000000e+00f},
    {14,20,5,4,2.000000000e+00f},
    {0,16,10,8,-1.000000000e+00f},
    {0,16,5,4,2.000000000e+00f},
    {5,20,5,4,2.000000000e+00f},
    {10,12,12,5,-1.000000000e+00f},
    {14,12,4,5,3.000000000e+00f},
    {6,16,10,8,-1.000000000e+00f},
    {6,16,5,4,2.000000000e+00f},
    {11,20,5,4,2.000000000e+00f},
    {7,6,12,6,-1.000000000e+00f},
    {13,6,6,3,2.000000000e+00f},
    {7,9,6,3,2.000000000e+00f},
    {9,6,4,18,-1.000000000e+00f},
    {9,6,2,9,2.000000000e+00f},
    {11,15,2,9,2.000000000e+00f},
    {10,9,6,14,-1.000000000e+00f},
    {13,9,3,7,2.000000000e+00f},
    {10,16,3,7,2.000000000e+00f},
    {8,9,6,14,-1.000000000e+00f},
    {8,9,3,7,2.000000000e+00f},
    {11,16,3,7,2.000000000e+00f},
    {7,4,11,12,-1.000000000e+00f},
    {7,10,11,6,2.000000000e+00f},
    {4,8,6,16,-1.000000000e+00f},
    {4,8,3,8,2.000000000e+00f},
    {7,16,3,8,2.000000000e+00f},
    {17,3,4,21,-1.000000000e+00f},
    {17,10,4,7,3.000000000e+00f},
    {3,3,4,21,-1.000000000e+00f},
    {3,10,4,7,3.000000000e+00f},
    {10,1,8,18,-1.000000000e+00f},
    {14,1,4,9,2.000000000e+00f},
    {10,10,4,9,2.000000000e+00f},
    {2,5,16,8,-1.000000000e+00f},
    {2,5,8,4,2.000000000e+00f},
    {10,9,8,4,2.000000000e+00f},
    {3,6,18,12,-1.000000000e+00f},
    {3,10,18,4,3.000000000e+00f},
    {4,10,16,12,-1.000000000e+00f},
    {4,14,16,4,3.000000000e+00f},
    {15,4,8,20,-1.000000000e+00f},
    {19,4,4,10,2.000000000e+00f},
    {15,14,4,10,2.000000000e+00f},
    {7,2,9,6,-1.000000000e+00f},
    {10,2,3,6,3.000000000e+00f},
    {15,4,8,20,-1.000000000e+00f},
    {19,4,4,10,2.000000000e+00f},
    {15,14,4,10,2.000000000e+00f},
    {1,4,8,20,-1.000000000e+00f},
    {1,4,4,10,2.000000000e+00f},
    {5,14,4,10,2.000000000e+00f},
    {11,8,8,14,-1.000000000e+00f},
    {15,8,4,7,2.000000000e+00f},
    {11,15,4,7,2.000000000e+00f},
    {5,8,8,14,-1.000000000e+00f},
    {5,8,4,7,2.000000000e+00f},
    {9,15,4,7,2.000000000e+00f},
    {10,13,5,8,-1.000000000e+00f},
    {10,17,5,4,2.000000000e+00f},
    {4,13,7,9,-1.000000000e+00f},
    {4,16,7,3,3.000000000e+00f},
    {0,13,24,10,-1.000000000e+00f},
    {0,18,24,5,2.000000000e+00f},
    {4,2,8,11,-1.000000000e+00f},
    {8,2,4,11,2.000000000e+00f},
    {10,2,8,16,-1.000000000e+00f},
    {14,2,4,8,2.000000000e+00f},
    {10,10,4,8,2.000000000e+00f},
    {0,2,24,6,-1.000000000e+00f},
    {0,2,12,3,2.000000000e+00f},
    {12,5,12,3,2.000000000e+00f},
    {6,0,12,9,-1.000000000e+00f},
    {6,3,12,3,3.000000000e+00f},
    {1,2,12,12,-1.000000000e+00f},
    {1,2,6,6,2.000000000e+00f},
    {7,8,6,6,2.000000000e+00f},
    {18,5,6,9,-1.000000000e+00f},
    {18,8,6,3,3.000000000e+00f},
    {4,3,8,10,-1.000000000e+00f},
    {4,3,4,5,2.000000000e+00f},
    {8,8,4,5,2.000000000e+00f},
    {6,21,18,3,-1.000000000e+00f},
    {6,22,18,1,3.000000000e+00f},
    {1,10,18,2,-1.000000000e+00f},
    {1,11,18,1,2.000000000e+00f},
    {1,10,22,3,-1.000000000e+00f},
    {1,11,22,1,3.000000000e+00f},
    {2,8,12,9,-1.000000000e+00f},
    {2,11,12,3,3.000000000e+00f},
    {12,8,12,6,-1.000000000e+00f},
    {18,8,6,3,2.000000000e+00f},
    {12,11,6,3,2.000000000e+00f},
    {0,8,12,6,-1.000000000e+00f},
    {0,8,6,3,2.000000000e+00f},
    {6,11,6,3,2.000000000e+00f},
    {10,15,6,9,-1.000000000e+00f},
    {12,15,2,9,3.000000000e+00f},
    {7,13,9,6,-1.000000000e+00f},
    {7,15,9,2,3.000000000e+00f},
    {9,8,7,12,-1.000000000e+00f},
    {9,14,7,6,2.000000000e+00f},
    {4,13,9,6,-1.000000000e+00f},
    {7,13,3,6,3.000000000e+00f},
    {6,15,18,4,-1.000000000e+00f},
    {12,15,6,4,3.000000000e+00f},
    {5,4,4,16,-1.000000000e+00f},
    {7,4,2,16,2.000000000e+00f},
    {10,15,6,9,-1.000000000e+00f},
    {12,15,2,9,3.000000000e+00f},
    {8,15,6,9,-1.000000000e+00f},
    {10,15,2,9,3.000000000e+00f},
    {9,11,12,10,-1.000000000e+00f},
    {15,11,6,5,2.000000000e+00f},
    {9,16,6,5,2.000000000e+00f},
    {3,6,14,6,-1.000000000e+00f},
    {3,8,14,2,3.000000000e+00f},
    {4,2,17,8,-1.000000000e+00f},
    {4,6,17,4,2.000000000e+00f},
    {6,2,12,21,-1.000000000e+00f},
    {6,9,12,7,3.000000000e+00f},
    {8,1,9,9,-1.000000000e+00f},
    {8,4,9,3,3.000000000e+00f},
    {0,7,24,3,-1.000000000e+00f},
    {12,7,12,3,2.000000000e+00f},
    {11,6,9,10,-1.000000000e+00f},
    {11,11,9,5,2.000000000e+00f},
    {2,11,18,3,-1.000000000e+00f},
    {2,12,18,1,3.000000000e+00f},
    {8,16,9,4,-1.000000000e+00f},
    {8,18,9,2,2.000000000e+00f},
    {0,0,9,6,-1.000000000e+00f},
    {0,2,9,2,3.000000000e+00f},
    {0,11,24,6,-1.000000000e+00f},
    {0,13,24,2,3.000000000e+00f},
    {2,9,20,6,-1.000000000e+00f},
    {2,12,20,3,2.000000000e+00f},
    {4,5,16,12,-1.000000000e+00f},
    {12,5,8,6,2.000000000e+00f},
    {4,11,8,6,2.000000000e+00f},
    {10,2,4,15,-1.000000000e+00f},
    {10,7,4,5,3.000000000e+00f},
    {7,3,10,4,-1.000000000e+00f},
    {7,5,10,2,2.000000000e+00f},
    {9,15,6,8,-1.000000000e+00f},
    {9,19,6,4,2.000000000e+00f},
    {17,0,7,10,-1.000000000e+00f},
    {17,5,7,5,2.000000000e+00f},
    {0,0,7,10,-1.000000000e+00f},
    {0,5,7,5,2.000000000e+00f},
    {16,1,6,12,-1.000000000e+00f},
    {19,1,3,6,2.000000000e+00f},
    {16,7,3,6,2.000000000e+00f},
    {1,0,19,8,-1.000000000e+00f},
    {1,4,19,4,2.000000000e+00f},
    {12,2,9,4,-1.000000000e+00f},
    {12,4,9,2,2.000000000e+00f},
    {3,2,9,4,-1.000000000e+00f},
    {3,4,9,2,2.000000000e+00f},
    {12,2,10,6,-1.000000000e+00f},
    {12,4,10,2,3.000000000e+00f},
    {3,4,18,2,-1.000000000e+00f},
    {12,4,9,2,2.000000000e+00f},
    {12,1,4,9,-1.000000000e+00f},
    {12,1,2,9,2.000000000e+00f},
    {8,1,4,9,-1.000000000e+00f},
    {10,1,2,9,2.000000000e+00f},
    {10,5,8,10,-1.000000000e+00f},
    {14,5,4,5,2.000000000e+00f},
    {10,10,4,5,2.000000000e+00f},
    {6,4,12,13,-1.000000000e+00f},
    {10,4,4,13,3.000000000e+00f},
    {13,5,6,6,-1.000000000e+00f},
    {13,5,3,6,2.000000000e+00f},
    {1,5,12,3,-1.000000000e+00f},
    {7,5,6,3,2.000000000e+00f},
    {7,5,10,6,-1.000000000e+00f},
    {7,7,10,2,3.000000000e+00f},
    {2,0,21,5,-1.000000000e+00f},
    {9,0,7,5,3.000000000e+00f},
    {0,8,9,9,-1.000000000e+00f},
    {0,11,9,3,3.000000000e+00f},
    {9,6,6,9,-1.000000000e+00f},
    {11,6,2,9,3.000000000e+00f},
    {0,3,6,7,-1.000000000e+00f},
    {3,3,3,7,2.000000000e+00f},
    {9,18,12,6,-1.000000000e+00f},
    {15,18,6,3,2.000000000e+00f},
    {9,21,6,3,2.000000000e+00f},
    {2,8,20,6,-1.000000000e+00f},
    {2,8,10,3,2.000000000e+00f},
    {12,11,10,3,2.000000000e+00f},
    {13,2,10,4,-1.000000000e+00f},
    {13,4,10,2,2.000000000e+00f},
    {4,5,5,18,-1.000000000e+00f},
    {4,11,5,6,3.000000000e+00f},
    {20,4,4,9,-1.000000000e+00f},
    {20,4,2,9,2.000000000e+00f},
    {8,6,8,14,-1.000000000e+00f},
    {8,13,8,7,2.000000000e+00f},
    {0,1,24,6,-1.000000000e+00f},
    {12,1,12,3,2.000000000e+00f},
    {0,4,12,3,2.000000000e+00f},
    {0,4,4,9,-1.000000000e+00f},
    {2,4,2,9,2.000000000e+00f},
    {3,6,18,3,-1.000000000e+00f},
    {3,7,18,1,3.000000000e+00f},
    {3,17,16,6,-1.000000000e+00f},
    {3,19,16,2,3.000000000e+00f},
    {13,6,6,9,-1.000000000e+00f},
    {13,9,6,3,3.000000000e+00f},
    {5,6,14,6,-1.000000000e+00f},
    {5,6,7,3,2.000000000e+00f},
    {12,9,7,3,2.000000000e+00f},
    {13,5,8,10,-1.000000000e+00f},
    {17,5,4,5,2.000000000e+00f},
    {13,10,4,5,2.000000000e+00f},
    {2,2,20,3,-1.000000000e+00f},
    {2,3,20,1,3.000000000e+00f},
    {9,2,9,6,-1.000000000e+00f},
    {12,2,3,6,3.000000000e+00f},
    {8,6,6,9,-1.000000000e+00f},
    {10,6,2,9,3.000000000e+00f},
    {12,3,4,11,-1.000000000e+00f},
    {12,3,2,11,2.000000000e+00f},
    {8,3,4,11,-1.000000000e+00f},
    {10,3,2,11,2.000000000e+00f},
    {8,3,8,10,-1.000000000e+00f},
    {12,3,4,5,2.000000000e+00f},
    {8,8,4,5,2.000000000e+00f},
    {11,1,2,18,-1.000000000e+00f},
    {12,1,1,18,2.000000000e+00f},
    {9,2,9,6,-1.000000000e+00f},
    {12,2,3,6,3.000000000e+00f},
    {0,2,19,3,-1.000000000e+00f},
    {0,3,19,1,3.000000000e+00f},
    {9,14,9,6,-1.000000000e+00f},
    {9,16,9,2,3.000000000e+00f},
    {1,8,18,5,-1.000000000e+00f},
    {7,8,6,5,3.000000000e+00f},
    {12,0,6,9,-1.000000000e+00f},
    {14,0,2,9,3.000000000e+00f},
    {6,0,6,9,-1.000000000e+00f},
    {8,0,2,9,3.000000000e+00f},
    {13,6,4,15,-1.000000000e+00f},
    {13,11,4,5,3.000000000e+00f},
    {1,5,18,3,-1.000000000e+00f},
    {1,6,18,1,3.000000000e+00f},
    {9,7,14,6,-1.000000000e+00f},
    {9,9,14,2,3.000000000e+00f},
    {2,16,18,3,-1.000000000e+00f},
    {2,17,18,1,3.000000000e+00f},
    {15,17,9,6,-1.000000000e+00f},
    {15,19,9,2,3.000000000e+00f},
    {0,8,12,6,-1.000000000e+00f},
    {0,8,6,3,2.000000000e+00f},
    {6,11,6,3,2.000000000e+00f},
    {9,13,7,8,-1.000000000e+00f},
    {9,17,7,4,2.000000000e+00f},
    {2,17,20,3,-1.000000000e+00f},
    {2,18,20,1,3.000000000e+00f},
    {15,17,9,6,-1.000000000e+00f},
    {15,19,9,2,3.000000000e+00f},
    {4,0,15,4,-1.000000000e+00f},
    {4,2,15,2,2.000000000e+00f},
    {17,2,6,6,-1.000000000e+00f},
    {17,5,6,3,2.000000000e+00f},
    {0,3,6,9,-1.000000000e+00f},
    {0,6,6,3,3.000000000e+00f},
    {15,17,9,6,-1.000000000e+00f},
    {15,19,9,2,3.000000000e+00f},
    {0,17,9,6,-1.000000000e+00f},
    {0,19,9,2,3.000000000e+00f},
    {9,18,12,6,-1.000000000e+00f},
    {15,18,6,3,2.000000000e+00f},
    {9,21,6,3,2.000000000e+00f},
    {3,15,6,9,-1.000000000e+00f},
    {3,18,6,3,3.000000000e+00f},
    {16,13,8,10,-1.000000000e+00f},
    {20,13,4,5,2.000000000e+00f},
    {16,18,4,5,2.000000000e+00f},
    {0,14,24,4,-1.000000000e+00f},
    {8,14,8,4,3.000000000e+00f},
    {13,18,6,6,-1.000000000e+00f},
    {13,18,3,6,2.000000000e+00f},
    {0,13,8,10,-1.000000000e+00f},
    {0,13,4,5,2.000000000e+00f},
    {4,18,4,5,2.000000000e+00f},
    {0,14,24,6,-1.000000000e+00f},
    {0,17,24,3,2.000000000e+00f},
    {5,2,12,8,-1.000000000e+00f},
    {5,2,6,4,2.000000000e+00f},
    {11,6,6,4,2.000000000e+00f},
    {8,9,9,6,-1.000000000e+00f},
    {11,9,3,6,3.000000000e+00f},
    {4,3,16,4,-1.000000000e+00f},
    {4,5,16,2,2.000000000e+00f},
    {10,2,4,10,-1.000000000e+00f},
    {10,7,4,5,2.000000000e+00f},
    {8,4,5,8,-1.000000000e+00f},
    {8,8,5,4,2.000000000e+00f},
    {11,5,9,12,-1.000000000e+00f},
    {11,9,9,4,3.000000000e+00f},
    {4,5,9,12,-1.000000000e+00f},
    {4,9,9,4,3.000000000e+00f},
    {14,6,6,9,-1.000000000e+00f},
    {14,9,6,3,3.000000000e+00f},
    {2,4,20,12,-1.000000000e+00f},
    {2,8,20,4,3.000000000e+00f},
    {4,4,17,16,-1.000000000e+00f},
    {4,12,17,8,2.000000000e+00f},
    {8,7,7,6,-1.000000000e+00f},
    {8,10,7,3,2.000000000e+00f},
    {1,9,23,2,-1.000000000e+00f},
    {1,10,23,1,2.000000000e+00f},
    {7,0,6,9,-1.000000000e+00f},
    {9,0,2,9,3.000000000e+00f},
    {13,3,4,9,-1.000000000e+00f},
    {13,3,2,9,2.000000000e+00f},
    {8,1,6,13,-1.000000000e+00f},
    {10,1,2,13,3.000000000e+00f},
    {4,22,18,2,-1.000000000e+00f},
    {4,23,18,1,2.000000000e+00f},
    {3,10,9,6,-1.000000000e+00f},
    {6,10,3,6,3.000000000e+00f},
    {14,0,2,24,-1.000000000e+00f},
    {14,0,1,24,2.000000000e+00f},
    {8,0,2,24,-1.000000000e+00f},
    {9,0,1,24,2.000000000e+00f},
    {3,2,18,10,-1.000000000e+00f},
    {9,2,6,10,3.000000000e+00f},
    {4,13,15,6,-1.000000000e+00f},
    {9,13,5,6,3.000000000e+00f},
    {3,21,18,3,-1.000000000e+00f},
    {9,21,6,3,3.000000000e+00f},
    {9,1,4,11,-1.000000000e+00f},
    {11,1,2,11,2.000000000e+00f},
    {9,7,10,4,-1.000000000e+00f},
    {9,7,5,4,2.000000000e+00f},
    {7,0,10,18,-1.000000000e+00f},
    {12,0,5,18,2.000000000e+00f},
    {12,1,6,16,-1.000000000e+00f},
    {14,1,2,16,3.000000000e+00f},
    {6,1,6,16,-1.000000000e+00f},
    {8,1,2,16,3.000000000e+00f},
    {18,2,6,6,-1.000000000e+00f},
    {18,5,6,3,2.000000000e+00f},
    {3,5,18,2,-1.000000000e+00f},
    {3,6,18,1,2.000000000e+00f},
    {18,2,6,6,-1.000000000e+00f},
    {18,5,6,3,2.000000000e+00f},
    {0,2,6,6,-1.000000000e+00f},
    {0,5,6,3,2.000000000e+00f},
    {13,11,11,6,-1.000000000e+00f},
    {13,13,11,2,3.000000000e+00f},
    {5,7,10,4,-1.000000000e+00f},
    {10,7,5,4,2.000000000e+00f},
    {11,9,10,7,-1.000000000e+00f},
    {11,9,5,7,2.000000000e+00f},
    {3,9,10,7,-1.000000000e+00f},
    {8,9,5,7,2.000000000e+00f},
    {16,4,6,6,-1.000000000e+00f},
    {16,4,3,6,2.000000000e+00f},
    {5,6,10,8,-1.000000000e+00f},
    {5,6,5,4,2.000000000e+00f},
    {10,10,5,4,2.000000000e+00f},
    {7,21,16,3,-1.000000000e+00f},
    {7,21,8,3,2.000000000e+00f},
    {1,21,16,3,-1.000000000e+00f},
    {9,21,8,3,2.000000000e+00f},
    {2,5,22,14,-1.000000000e+00f},
    {13,5,11,7,2.000000000e+00f},
    {2,12,11,7,2.000000000e+00f},
    {3,10,8,10,-1.000000000e+00f},
    {3,10,4,5,2.000000000e+00f},
    {7,15,4,5,2.000000000e+00f},
    {17,0,6,12,-1.000000000e+00f},
    {20,0,3,6,2.000000000e+00f},
    {17,6,3,6,2.000000000e+00f},
    {5,2,6,18,-1.000000000e+00f},
    {7,2,2,18,3.000000000e+00f},
    {13,0,6,9,-1.000000000e+00f},
    {15,0,2,9,3.000000000e+00f},
    {0,12,7,9,-1.000000000e+00f},
    {0,15,7,3,3.000000000e+00f},
    {15,13,8,10,-1.000000000e+00f},
    {19,13,4,5,2.000000000e+00f},
    {15,18,4,5,2.000000000e+00f},
    {1,0,6,12,-1.000000000e+00f},
    {1,0,3,6,2.000000000e+00f},
    {4,6,3,6,2.000000000e+00f},
    {12,1,3,12,-1.000000000e+00f},
    {12,7,3,6,2.000000000e+00f},
    {1,13,8,10,-1.000000000e+00f},
    {1,13,4,5,2.000000000e+00f},
    {5,18,4,5,2.000000000e+00f},
    {3,21,19,2,-1.000000000e+00f},
    {3,22,19,1,2.000000000e+00f},
    {6,3,4,13,-1.000000000e+00f},
    {8,3,2,13,2.000000000e+00f},
    {5,10,18,3,-1.000000000e+00f},
    {5,11,18,1,3.000000000e+00f},
    {9,3,5,12,-1.000000000e+00f},
    {9,7,5,4,3.000000000e+00f},
    {11,2,4,15,-1.000000000e+00f},
    {11,7,4,5,3.000000000e+00f},
    {4,1,16,4,-1.000000000e+00f},
    {4,3,16,2,2.000000000e+00f},
    {6,0,18,3,-1.000000000e+00f},
    {6,1,18,1,3.000000000e+00f},
    {5,1,10,8,-1.000000000e+00f},
    {5,1,5,4,2.000000000e+00f},
    {10,5,5,4,2.000000000e+00f},
    {11,18,12,6,-1.000000000e+00f},
    {17,18,6,3,2.000000000e+00f},
    {11,21,6,3,2.000000000e+00f},
    {5,15,12,3,-1.000000000e+00f},
    {11,15,6,3,2.000000000e+00f},
    {1,10,22,4,-1.000000000e+00f},
    {1,10,11,4,2.000000000e+00f},
    {7,9,9,6,-1.000000000e+00f},
    {10,9,3,6,3.000000000e+00f},
    {6,11,12,5,-1.000000000e+00f},
    {10,11,4,5,3.000000000e+00f},
    {6,7,10,7,-1.000000000e+00f},
    {11,7,5,7,2.000000000e+00f},
    {11,2,8,10,-1.000000000e+00f},
    {11,2,4,10,2.000000000e+00f},
    {5,2,8,10,-1.000000000e+00f},
    {9,2,4,10,2.000000000e+00f},
    {6,4,18,6,-1.000000000e+00f},
    {15,4,9,3,2.000000000e+00f},
    {6,7,9,3,2.000000000e+00f},
    {0,5,10,9,-1.000000000e+00f},
    {0,8,10,3,3.000000000e+00f},
    {2,7,21,6,-1.000000000e+00f},
    {2,9,21,2,3.000000000e+00f},
    {0,4,22,16,-1.000000000e+00f},
    {0,4,11,8,2.000000000e+00f},
    {11,12,11,8,2.000000000e+00f},
    {9,0,6,22,-1.000000000e+00f},
    {9,11,6,11,2.000000000e+00f},
    {9,1,3,12,-1.000000000e+00f},
    {9,7,3,6,2.000000000e+00f},
    {12,0,12,18,-1.000000000e+00f},
    {18,0,6,9,2.000000000e+00f},
    {12,9,6,9,2.000000000e+00f},
    {0,0,12,18,-1.000000000e+00f},
    {0,0,6,9,2.000000000e+00f},
    {6,9,6,9,2.000000000e+00f},
    {1,1,22,4,-1.000000000e+00f},
    {12,1,11,2,2.000000000e+00f},
    {1,3,11,2,2.000000000e+00f},
    {3,0,18,4,-1.000000000e+00f},
    {3,2,18,2,2.000000000e+00f},
    {2,5,22,6,-1.000000000e+00f},
    {2,7,22,2,3.000000000e+00f},
    {5,0,6,9,-1.000000000e+00f},
    {5,3,6,3,3.000000000e+00f},
    {10,14,6,9,-1.000000000e+00f},
    {12,14,2,9,3.000000000e+00f},
    {8,14,6,9,-1.000000000e+00f},
    {10,14,2,9,3.000000000e+00f},
    {5,18,18,3,-1.000000000e+00f},
    {5,19,18,1,3.000000000e+00f},
    {6,0,6,13,-1.000000000e+00f},
    {9,0,3,13,2.000000000e+00f},
    {7,4,12,4,-1.000000000e+00f},
    {7,4,6,4,2.000000000e+00f},
    {5,2,12,6,-1.000000000e+00f},
    {9,2,4,6,3.000000000e+00f},
    {4,1,18,3,-1.000000000e+00f},
    {4,2,18,1,3.000000000e+00f},
    {0,8,6,12,-1.000000000e+00f},
    {0,12,6,4,3.000000000e+00f},
    {9,15,6,9,-1.000000000e+00f},
    {11,15,2,9,3.000000000e+00f},
    {9,10,6,13,-1.000000000e+00f},
    {11,10,2,13,3.000000000e+00f},
    {6,17,18,2,-1.000000000e+00f},
    {6,18,18,1,2.000000000e+00f},
    {9,4,6,9,-1.000000000e+00f},
    {11,4,2,9,3.000000000e+00f},
    {10,0,6,9,-1.000000000e+00f},
    {12,0,2,9,3.000000000e+00f},
    {5,6,10,8,-1.000000000e+00f},
    {5,6,5,4,2.000000000e+00f},
    {10,10,5,4,2.000000000e+00f},
    {14,9,5,8,-1.000000000e+00f},
    {14,13,5,4,2.000000000e+00f},
    {5,9,5,8,-1.000000000e+00f},
    {5,13,5,4,2.000000000e+00f},
    {14,11,9,6,-1.000000000e+00f},
    {14,13,9,2,3.000000000e+00f},
    {0,2,23,15,-1.000000000e+00f},
    {0,7,23,5,3.000000000e+00f},
    {16,0,8,12,-1.000000000e+00f},
    {16,6,8,6,2.000000000e+00f},
    {4,15,6,9,-1.000000000e+00f},
    {4,18,6,3,3.000000000e+00f},
    {8,18,9,4,-1.000000000e+00f},
    {8,20,9,2,2.000000000e+00f},
    {0,17,18,3,-1.000000000e+00f},
    {0,18,18,1,3.000000000e+00f},
    {13,11,11,6,-1.000000000e+00f},
    {13,13,11,2,3.000000000e+00f},
    {0,11,11,6,-1.000000000e+00f},
    {0,13,11,2,3.000000000e+00f},
    {0,9,24,6,-1.000000000e+00f},
    {12,9,12,3,2.000000000e+00f},
    {0,12,12,3,2.000000000e+00f},
    {6,16,8,8,-1.000000000e+00f},
    {6,20,8,4,2.000000000e+00f},
    {10,16,14,6,-1.000000000e+00f},
    {10,18,14,2,3.000000000e+00f},
    {1,1,21,3,-1.000000000e+00f},
    {1,2,21,1,3.000000000e+00f},
    {0,2,24,3,-1.000000000e+00f},
    {0,2,12,3,2.000000000e+00f},
    {2,15,8,5,-1.000000000e+00f},
    {6,15,4,5,2.000000000e+00f},
    {2,11,21,3,-1.000000000e+00f},
    {9,11,7,3,3.000000000e+00f},
    {1,18,12,6,-1.000000000e+00f},
    {1,18,6,3,2.000000000e+00f},
    {7,21,6,3,2.000000000e+00f},
    {10,14,4,10,-1.000000000e+00f},
    {10,19,4,5,2.000000000e+00f},
    {7,7,4,10,-1.000000000e+00f},
    {7,12,4,5,2.000000000e+00f},
    {9,8,6,12,-1.000000000e+00f},
    {9,12,6,4,3.000000000e+00f},
    {7,1,9,6,-1.000000000e+00f},
    {10,1,3,6,3.000000000e+00f},
    {3,14,19,2,-1.000000000e+00f},
    {3,15,19,1,2.000000000e+00f},
    {7,7,10,10,-1.000000000e+00f},
    {7,7,5,5,2.000000000e+00f},
    {12,12,5,5,2.000000000e+00f},
    {3,12,18,12,-1.000000000e+00f},
    {3,12,9,12,2.000000000e+00f},
    {8,0,6,12,-1.000000000e+00f},
    {10,0,2,12,3.000000000e+00f},
    {3,0,17,9,-1.000000000e+00f},
    {3,3,17,3,3.000000000e+00f},
    {6,0,12,11,-1.000000000e+00f},
    {10,0,4,11,3.000000000e+00f},
    {1,0,6,13,-1.000000000e+00f},
    {4,0,3,13,2.000000000e+00f},
    {5,8,16,6,-1.000000000e+00f},
    {5,11,16,3,2.000000000e+00f},
    {8,8,5,12,-1.000000000e+00f},
    {8,14,5,6,2.000000000e+00f},
    {3,21,18,3,-1.000000000e+00f},
    {9,21,6,3,3.000000000e+00f},
    {0,0,6,6,-1.000000000e+00f},
    {3,0,3,6,2.000000000e+00f},
    {2,0,20,3,-1.000000000e+00f},
    {2,1,20,1,3.000000000e+00f},
    {4,6,15,10,-1.000000000e+00f},
    {9,6,5,10,3.000000000e+00f},
    {9,6,6,9,-1.000000000e+00f},
    {11,6,2,9,3.000000000e+00f},
    {9,0,6,9,-1.000000000e+00f},
    {11,0,2,9,3.000000000e+00f},
    {14,0,6,9,-1.000000000e+00f},
    {16,0,2,9,3.000000000e+00f},
    {7,16,9,6,-1.000000000e+00f},
    {7,18,9,2,3.000000000e+00f},
    {14,0,6,9,-1.000000000e+00f},
    {16,0,2,9,3.000000000e+00f},
    {4,0,6,9,-1.000000000e+00f},
    {6,0,2,9,3.000000000e+00f},
    {17,1,6,16,-1.000000000e+00f},
    {19,1,2,16,3.000000000e+00f},
    {1,1,6,16,-1.000000000e+00f},
    {3,1,2,16,3.000000000e+00f},
    {14,13,6,9,-1.000000000e+00f},
    {14,16,6,3,3.000000000e+00f},
    {0,0,6,9,-1.000000000e+00f},
    {0,3,6,3,3.000000000e+00f},
    {9,5,6,6,-1.000000000e+00f},
    {9,5,3,6,2.000000000e+00f},
    {3,10,9,6,-1.000000000e+00f},
    {6,10,3,6,3.000000000e+00f},
    {14,7,3,16,-1.000000000e+00f},
    {14,15,3,8,2.000000000e+00f},
    {4,10,14,12,-1.000000000e+00f},
    {4,10,7,6,2.000000000e+00f},
    {11,16,7,6,2.000000000e+00f},
    {7,6,12,6,-1.000000000e+00f},
    {7,8,12,2,3.000000000e+00f},
    {7,2,4,20,-1.000000000e+00f},
    {9,2,2,20,2.000000000e+00f},
    {14,13,6,9,-1.000000000e+00f},
    {14,16,6,3,3.000000000e+00f},
    {10,6,4,9,-1.000000000e+00f},
    {12,6,2,9,2.000000000e+00f},
    {14,13,6,9,-1.000000000e+00f},
    {14,16,6,3,3.000000000e+00f},
    {5,20,14,4,-1.000000000e+00f},
    {5,22,14,2,2.000000000e+00f},
    {4,4,16,12,-1.000000000e+00f},
    {4,10,16,6,2.000000000e+00f},
    {9,6,6,9,-1.000000000e+00f},
    {11,6,2,9,3.000000000e+00f},
    {3,0,21,4,-1.000000000e+00f},
    {3,2,21,2,2.000000000e+00f},
    {4,13,6,9,-1.000000000e+00f},
    {4,16,6,3,3.000000000e+00f},
    {16,16,5,8,-1.000000000e+00f},
    {16,20,5,4,2.000000000e+00f},
    {4,0,16,16,-1.000000000e+00f},
    {4,0,8,8,2.000000000e+00f},
    {12,8,8,8,2.000000000e+00f},
    {6,6,14,6,-1.000000000e+00f},
    {13,6,7,3,2.000000000e+00f},
    {6,9,7,3,2.000000000e+00f},
    {10,5,4,15,-1.000000000e+00f},
    {10,10,4,5,3.000000000e+00f},
    {9,15,12,8,-1.000000000e+00f},
    {15,15,6,4,2.000000000e+00f},
    {9,19,6,4,2.000000000e+00f},
    {6,7,12,4,-1.000000000e+00f},
    {12,7,6,4,2.000000000e+00f},
    {5,6,14,6,-1.000000000e+00f},
    {12,6,7,3,2.000000000e+00f},
    {5,9,7,3,2.000000000e+00f},
    {3,6,18,10,-1.000000000e+00f},
    {3,6,9,5,2.000000000e+00f},
    {12,11,9,5,2.000000000e+00f},
    {6,0,18,21,-1.000000000e+00f},
    {12,0,6,21,3.000000000e+00f},
    {0,0,24,21,-1.000000000e+00f},
    {8,0,8,21,3.000000000e+00f},
    {6,18,18,3,-1.000000000e+00f},
    {6,19,18,1,3.000000000e+00f},
    {0,15,9,6,-1.000000000e+00f},
    {0,17,9,2,3.000000000e+00f},
    {4,3,19,2,-1.000000000e+00f},
    {4,4,19,1,2.000000000e+00f},
    {0,3,24,2,-1.000000000e+00f},
    {0,4,24,1,2.000000000e+00f},
    {15,14,9,4,-1.000000000e+00f},
    {15,16,9,2,2.000000000e+00f},
    {0,14,9,4,-1.000000000e+00f},
    {0,16,9,2,2.000000000e+00f},
    {6,15,18,2,-1.000000000e+00f},
    {6,16,18,1,2.000000000e+00f},
    {3,17,18,3,-1.000000000e+00f},
    {3,18,18,1,3.000000000e+00f},
    {12,0,3,23,-1.000000000e+00f},
    {13,0,1,23,3.000000000e+00f},
    {6,0,8,6,-1.000000000e+00f},
    {6,3,8,3,2.000000000e+00f},
    {6,16,18,3,-1.000000000e+00f},
    {6,17,18,1,3.000000000e+00f},
    {9,0,3,23,-1.000000000e+00f},
    {10,0,1,23,3.000000000e+00f},
    {10,7,4,10,-1.000000000e+00f},
    {10,12,4,5,2.000000000e+00f},
    {7,8,10,12,-1.000000000e+00f},
    {7,12,10,4,3.000000000e+00f},
    {14,9,6,14,-1.000000000e+00f},
    {17,9,3,7,2.000000000e+00f},
    {14,16,3,7,2.000000000e+00f},
    {2,0,10,9,-1.000000000e+00f},
    {2,3,10,3,3.000000000e+00f},
    {11,1,5,12,-1.000000000e+00f},
    {11,7,5,6,2.000000000e+00f},
    {1,4,12,10,-1.000000000e+00f},
    {1,4,6,5,2.000000000e+00f},
    {7,9,6,5,2.000000000e+00f},
    {15,1,9,4,-1.000000000e+00f},
    {15,3,9,2,2.000000000e+00f},
    {1,2,8,10,-1.000000000e+00f},
    {1,2,4,5,2.000000000e+00f},
    {5,7,4,5,2.000000000e+00f},
    {10,1,5,12,-1.000000000e+00f},
    {10,5,5,4,3.000000000e+00f},
    {4,0,14,24,-1.000000000e+00f},
    {11,0,7,24,2.000000000e+00f},
    {7,17,10,4,-1.000000000e+00f},
    {7,19,10,2,2.000000000e+00f},
    {10,14,4,10,-1.000000000e+00f},
    {10,19,4,5,2.000000000e+00f},
    {13,15,6,9,-1.000000000e+00f},
    {15,15,2,9,3.000000000e+00f},
    {3,21,18,3,-1.000000000e+00f},
    {3,22,18,1,3.000000000e+00f},
    {13,15,6,9,-1.000000000e+00f},
    {15,15,2,9,3.000000000e+00f},
    {5,15,6,9,-1.000000000e+00f},
    {7,15,2,9,3.000000000e+00f},
    {10,6,4,18,-1.000000000e+00f},
    {12,6,2,9,2.000000000e+00f},
    {10,15,2,9,2.000000000e+00f},
    {7,3,6,11,-1.000000000e+00f},
    {9,3,2,11,3.000000000e+00f},
    {15,1,9,4,-1.000000000e+00f},
    {15,3,9,2,2.000000000e+00f},
    {5,4,14,8,-1.000000000e+00f},
    {5,8,14,4,2.000000000e+00f},
    {8,1,15,9,-1.000000000e+00f},
    {8,4,15,3,3.000000000e+00f},
    {7,2,8,10,-1.000000000e+00f},
    {7,2,4,5,2.000000000e+00f},
    {11,7,4,5,2.000000000e+00f},
    {12,2,6,12,-1.000000000e+00f},
    {12,2,3,12,2.000000000e+00f},
    {6,2,6,12,-1.000000000e+00f},
    {9,2,3,12,2.000000000e+00f},
    {7,7,12,4,-1.000000000e+00f},
    {7,7,6,4,2.000000000e+00f},
    {6,3,12,10,-1.000000000e+00f},
    {10,3,4,10,3.000000000e+00f},
    {5,6,16,6,-1.000000000e+00f},
    {13,6,8,3,2.000000000e+00f},
    {5,9,8,3,2.000000000e+00f},
    {3,1,18,9,-1.000000000e+00f},
    {9,1,6,9,3.000000000e+00f},
    {3,8,18,5,-1.000000000e+00f},
    {9,8,6,5,3.000000000e+00f},
    {0,0,24,22,-1.000000000e+00f},
    {0,0,12,11,2.000000000e+00f},
    {12,11,12,11,2.000000000e+00f},
    {14,16,9,6,-1.000000000e+00f},
    {14,18,9,2,3.000000000e+00f},
    {0,16,24,8,-1.000000000e+00f},
    {0,20,24,4,2.000000000e+00f},
    {1,19,22,4,-1.000000000e+00f},
    {12,19,11,2,2.000000000e+00f},
    {1,21,11,2,2.000000000e+00f},
    {1,16,9,6,-1.000000000e+00f},
    {1,18,9,2,3.000000000e+00f},
    {7,8,10,4,-1.000000000e+00f},
    {7,8,5,4,2.000000000e+00f},
    {9,15,6,9,-1.000000000e+00f},
    {11,15,2,9,3.000000000e+00f},
    {10,18,12,6,-1.000000000e+00f},
    {16,18,6,3,2.000000000e+00f},
    {10,21,6,3,2.000000000e+00f},
    {2,18,12,6,-1.000000000e+00f},
    {2,18,6,3,2.000000000e+00f},
    {8,21,6,3,2.000000000e+00f},
    {8,3,16,9,-1.000000000e+00f},
    {8,6,16,3,3.000000000e+00f},
    {0,5,10,6,-1.000000000e+00f},
    {0,7,10,2,3.000000000e+00f},
    {5,5,18,3,-1.000000000e+00f},
    {5,6,18,1,3.000000000e+00f},
    {2,6,9,6,-1.000000000e+00f},
    {2,9,9,3,2.000000000e+00f},
    {14,2,10,9,-1.000000000e+00f},
    {14,5,10,3,3.000000000e+00f},
    {3,6,18,3,-1.000000000e+00f},
    {3,7,18,1,3.000000000e+00f},
    {9,2,15,6,-1.000000000e+00f},
    {9,4,15,2,3.000000000e+00f},
    {4,8,15,6,-1.000000000e+00f},
    {4,10,15,2,3.000000000e+00f},
    {0,5,24,4,-1.000000000e+00f},
    {12,5,12,2,2.000000000e+00f},
    {0,7,12,2,2.000000000e+00f},
    {7,8,6,12,-1.000000000e+00f},
    {9,8,2,12,3.000000000e+00f},
    {11,0,6,9,-1.000000000e+00f},
    {13,0,2,9,3.000000000e+00f},
    {0,12,6,12,-1.000000000e+00f},
    {0,12,3,6,2.000000000e+00f},
    {3,18,3,6,2.000000000e+00f},
    {14,12,10,6,-1.000000000e+00f},
    {14,14,10,2,3.000000000e+00f},
    {2,7,18,9,-1.000000000e+00f},
    {2,10,18,3,3.000000000e+00f},
    {11,14,10,9,-1.000000000e+00f},
    {11,17,10,3,3.000000000e+00f},
    {7,6,10,8,-1.000000000e+00f},
    {7,6,5,4,2.000000000e+00f},
    {12,10,5,4,2.000000000e+00f},
    {6,6,14,6,-1.000000000e+00f},
    {13,6,7,3,2.000000000e+00f},
    {6,9,7,3,2.000000000e+00f},
    {4,13,9,7,-1.000000000e+00f},
    {7,13,3,7,3.000000000e+00f},
    {14,10,6,12,-1.000000000e+00f},
    {17,10,3,6,2.000000000e+00f},
    {14,16,3,6,2.000000000e+00f},
    {4,10,6,12,-1.000000000e+00f},
    {4,10,3,6,2.000000000e+00f},
    {7,16,3,6,2.000000000e+00f},
    {13,9,8,6,-1.000000000e+00f},
    {13,9,4,6,2.000000000e+00f},
    {8,3,4,14,-1.000000000e+00f},
    {10,3,2,14,2.000000000e+00f},
    {17,0,3,18,-1.000000000e+00f},
    {18,0,1,18,3.000000000e+00f},
    {4,12,16,12,-1.000000000e+00f},
    {12,12,8,12,2.000000000e+00f},
    {15,0,6,14,-1.000000000e+00f},
    {17,0,2,14,3.000000000e+00f},
    {3,0,6,14,-1.000000000e+00f},
    {5,0,2,14,3.000000000e+00f},
    {12,2,12,20,-1.000000000e+00f},
    {16,2,4,20,3.000000000e+00f},
    {0,2,12,20,-1.000000000e+00f},
    {4,2,4,20,3.000000000e+00f},
    {16,0,6,17,-1.000000000e+00f},
    {18,0,2,17,3.000000000e+00f},
    {2,0,6,17,-1.000000000e+00f},
    {4,0,2,17,3.000000000e+00f},
    {15,6,9,6,-1.000000000e+00f},
    {15,8,9,2,3.000000000e+00f},
    {0,6,9,6,-1.000000000e+00f},
    {0,8,9,2,3.000000000e+00f},
    {18,1,6,13,-1.000000000e+00f},
    {20,1,2,13,3.000000000e+00f},
    {0,1,6,13,-1.000000000e+00f},
    {2,1,2,13,3.000000000e+00f},
    {16,0,4,9,-1.000000000e+00f},
    {16,0,2,9,2.000000000e+00f},
    {5,10,12,7,-1.000000000e+00f},
    {9,10,4,7,3.000000000e+00f},
    {12,9,12,6,-1.000000000e+00f},
    {12,11,12,2,3.000000000e+00f},
    {0,9,12,6,-1.000000000e+00f},
    {0,11,12,2,3.000000000e+00f},
    {5,7,14,9,-1.000000000e+00f},
    {5,10,14,3,3.000000000e+00f},
    {0,15,20,3,-1.000000000e+00f},
    {0,16,20,1,3.000000000e+00f},
    {8,10,8,10,-1.000000000e+00f},
    {12,10,4,5,2.000000000e+00f},
    {8,15,4,5,2.000000000e+00f},
    {5,4,13,9,-1.000000000e+00f},
    {5,7,13,3,3.000000000e+00f},
    {10,2,6,18,-1.000000000e+00f},
    {10,8,6,6,3.000000000e+00f},
    {6,0,6,9,-1.000000000e+00f},
    {8,0,2,9,3.000000000e+00f},
    {6,9,12,4,-1.000000000e+00f},
    {6,11,12,2,2.000000000e+00f},
    {3,2,15,12,-1.000000000e+00f},
    {3,6,15,4,3.000000000e+00f},
    {12,0,12,5,-1.000000000e+00f},
    {16,0,4,5,3.000000000e+00f},
    {0,15,18,3,-1.000000000e+00f},
    {6,15,6,3,3.000000000e+00f},
    {0,14,24,5,-1.000000000e+00f},
    {8,14,8,5,3.000000000e+00f},
    {5,1,3,18,-1.000000000e+00f},
    {6,1,1,18,3.000000000e+00f},
    {10,0,4,14,-1.000000000e+00f},
    {10,0,2,14,2.000000000e+00f},
    {9,3,4,9,-1.000000000e+00f},
    {11,3,2,9,2.000000000e+00f},
    {8,2,12,6,-1.000000000e+00f},
    {14,2,6,3,2.000000000e+00f},
    {8,5,6,3,2.000000000e+00f},
    {0,4,17,4,-1.000000000e+00f},
    {0,6,17,2,2.000000000e+00f},
    {16,16,5,8,-1.000000000e+00f},
    {16,20,5,4,2.000000000e+00f},
    {3,16,5,8,-1.000000000e+00f},
    {3,20,5,4,2.000000000e+00f},
    {6,18,18,2,-1.000000000e+00f},
    {6,19,18,1,2.000000000e+00f},
    {0,0,12,5,-1.000000000e+00f},
    {4,0,4,5,3.000000000e+00f},
    {14,3,6,12,-1.000000000e+00f},
    {17,3,3,6,2.000000000e+00f},
    {14,9,3,6,2.000000000e+00f},
    {0,12,6,12,-1.000000000e+00f},
    {2,12,2,12,3.000000000e+00f},
    {2,3,21,3,-1.000000000e+00f},
    {2,4,21,1,3.000000000e+00f},
    {4,3,6,12,-1.000000000e+00f},
    {4,3,3,6,2.000000000e+00f},
    {7,9,3,6,2.000000000e+00f},
    {12,8,12,6,-1.000000000e+00f},
    {18,8,6,3,2.000000000e+00f},
    {12,11,6,3,2.000000000e+00f},
    {0,15,16,9,-1.000000000e+00f},
    {8,15,8,9,2.000000000e+00f},
    {6,13,18,5,-1.000000000e+00f},
    {6,13,9,5,2.000000000e+00f},
    {1,6,15,6,-1.000000000e+00f},
    {6,6,5,6,3.000000000e+00f},
    {11,9,9,6,-1.000000000e+00f},
    {14,9,3,6,3.000000000e+00f},
    {3,0,15,11,-1.000000000e+00f},
    {8,0,5,11,3.000000000e+00f},
    {15,3,3,18,-1.000000000e+00f},
    {15,9,3,6,3.000000000e+00f},
    {6,3,3,18,-1.000000000e+00f},
    {6,9,3,6,3.000000000e+00f},
    {9,5,10,8,-1.000000000e+00f},
    {14,5,5,4,2.000000000e+00f},
    {9,9,5,4,2.000000000e+00f},
    {4,4,16,8,-1.000000000e+00f},
    {4,4,8,4,2.000000000e+00f},
    {12,8,8,4,2.000000000e+00f},
    {7,7,12,3,-1.000000000e+00f},
    {7,7,6,3,2.000000000e+00f},
    {5,0,9,13,-1.000000000e+00f},
    {8,0,3,13,3.000000000e+00f},
    {11,0,6,9,-1.000000000e+00f},
    {13,0,2,9,3.000000000e+00f},
    {7,0,6,9,-1.000000000e+00f},
    {9,0,2,9,3.000000000e+00f},
    {8,1,10,9,-1.000000000e+00f},
    {8,4,10,3,3.000000000e+00f},
    {0,2,18,2,-1.000000000e+00f},
    {0,3,18,1,2.000000000e+00f},
    {10,13,14,6,-1.000000000e+00f},
    {17,13,7,3,2.000000000e+00f},
    {10,16,7,3,2.000000000e+00f},
    {0,13,14,6,-1.000000000e+00f},
    {0,13,7,3,2.000000000e+00f},
    {7,16,7,3,2.000000000e+00f},
    {20,2,3,21,-1.000000000e+00f},
    {21,2,1,21,3.000000000e+00f},
    {0,9,5,12,-1.000000000e+00f},
    {0,13,5,4,3.000000000e+00f},
    {12,6,12,6,-1.000000000e+00f},
    {12,8,12,2,3.000000000e+00f},
    {1,8,20,3,-1.000000000e+00f},
    {1,9,20,1,3.000000000e+00f},
    {5,7,19,3,-1.000000000e+00f},
    {5,8,19,1,3.000000000e+00f},
    {1,12,9,6,-1.000000000e+00f},
    {1,14,9,2,3.000000000e+00f},
    {6,10,14,12,-1.000000000e+00f},
    {6,14,14,4,3.000000000e+00f},
    {5,6,14,18,-1.000000000e+00f},
    {5,12,14,6,3.000000000e+00f},
    {11,12,9,7,-1.000000000e+00f},
    {14,12,3,7,3.000000000e+00f},
    {1,15,18,4,-1.000000000e+00f},
    {1,17,18,2,2.000000000e+00f},
    {11,14,6,9,-1.000000000e+00f},
    {11,17,6,3,3.000000000e+00f},
    {0,8,18,4,-1.000000000e+00f},
    {0,8,9,2,2.000000000e+00f},
    {9,10,9,2,2.000000000e+00f},
    {3,10,20,6,-1.000000000e+00f},
    {13,10,10,3,2.000000000e+00f},
    {3,13,10,3,2.000000000e+00f},
    {1,10,20,6,-1.000000000e+00f},
    {1,10,10,3,2.000000000e+00f},
    {11,13,10,3,2.000000000e+00f},
    {0,9,24,2,-1.000000000e+00f},
    {0,9,12,2,2.000000000e+00f},
    {1,12,20,8,-1.000000000e+00f},
    {1,12,10,4,2.000000000e+00f},
    {11,16,10,4,2.000000000e+00f},
    {11,12,9,7,-1.000000000e+00f},
    {14,12,3,7,3.000000000e+00f},
    {4,12,9,7,-1.000000000e+00f},
    {7,12,3,7,3.000000000e+00f},
    {12,12,8,5,-1.000000000e+00f},
    {12,12,4,5,2.000000000e+00f},
    {4,12,8,5,-1.000000000e+00f},
    {8,12,4,5,2.000000000e+00f},
    {13,10,4,10,-1.000000000e+00f},
    {13,10,2,10,2.000000000e+00f},
    {1,15,20,2,-1.000000000e+00f},
    {11,15,10,2,2.000000000e+00f},
    {9,10,6,6,-1.000000000e+00f},
    {9,10,3,6,2.000000000e+00f},
    {0,1,21,3,-1.000000000e+00f},
    {7,1,7,3,3.000000000e+00f},
    {6,4,13,9,-1.000000000e+00f},
    {6,7,13,3,3.000000000e+00f},
    {6,5,12,5,-1.000000000e+00f},
    {10,5,4,5,3.000000000e+00f},
    {10,10,10,6,-1.000000000e+00f},
    {10,12,10,2,3.000000000e+00f},
    {6,12,5,8,-1.000000000e+00f},
    {6,16,5,4,2.000000000e+00f},
    {13,0,6,9,-1.000000000e+00f},
    {15,0,2,9,3.000000000e+00f},
    {2,10,18,6,-1.000000000e+00f},
    {8,10,6,6,3.000000000e+00f},
    {11,2,9,4,-1.000000000e+00f},
    {11,4,9,2,2.000000000e+00f},
    {1,20,21,3,-1.000000000e+00f},
    {8,20,7,3,3.000000000e+00f},
    {1,10,22,2,-1.000000000e+00f},
    {1,11,22,1,2.000000000e+00f},
    {0,17,18,3,-1.000000000e+00f},
    {0,18,18,1,3.000000000e+00f},
    {13,0,6,9,-1.000000000e+00f},
    {15,0,2,9,3.000000000e+00f},
    {5,0,6,9,-1.000000000e+00f},
    {7,0,2,9,3.000000000e+00f},
    {18,2,6,20,-1.000000000e+00f},
    {20,2,2,20,3.000000000e+00f},
    {0,2,6,20,-1.000000000e+00f},
    {2,2,2,20,3.000000000e+00f},
    {11,7,6,14,-1.000000000e+00f},
    {14,7,3,7,2.000000000e+00f},
    {11,14,3,7,2.000000000e+00f},
    {0,1,4,9,-1.000000000e+00f},
    {2,1,2,9,2.000000000e+00f},
    {12,14,9,4,-1.000000000e+00f},
    {12,16,9,2,2.000000000e+00f},
    {1,13,9,4,-1.000000000e+00f},
    {1,15,9,2,2.000000000e+00f},
    {7,6,15,6,-1.000000000e+00f},
    {7,8,15,2,3.000000000e+00f},
    {8,2,3,18,-1.000000000e+00f},
    {8,8,3,6,3.000000000e+00f},
    {6,6,12,6,-1.000000000e+00f},
    {12,6,6,3,2.000000000e+00f},
    {6,9,6,3,2.000000000e+00f},
    {2,19,20,4,-1.000000000e+00f},
    {2,19,10,2,2.000000000e+00f},
    {12,21,10,2,2.000000000e+00f},
    {14,15,6,9,-1.000000000e+00f},
    {14,18,6,3,3.000000000e+00f},
    {3,5,18,14,-1.000000000e+00f},
    {3,5,9,7,2.000000000e+00f},
    {12,12,9,7,2.000000000e+00f},
    {15,6,4,18,-1.000000000e+00f},
    {17,6,2,9,2.000000000e+00f},
    {15,15,2,9,2.000000000e+00f},
    {5,6,4,18,-1.000000000e+00f},
    {5,6,2,9,2.000000000e+00f},
    {7,15,2,9,2.000000000e+00f},
    {11,0,6,9,-1.000000000e+00f},
    {13,0,2,9,3.000000000e+00f},
    {7,0,6,9,-1.000000000e+00f},
    {9,0,2,9,3.000000000e+00f},
    {11,5,6,9,-1.000000000e+00f},
    {13,5,2,9,3.000000000e+00f},
    {9,5,6,6,-1.000000000e+00f},
    {12,5,3,6,2.000000000e+00f},
    {4,1,16,6,-1.000000000e+00f},
    {12,1,8,3,2.000000000e+00f},
    {4,4,8,3,2.000000000e+00f},
    {9,13,6,11,-1.000000000e+00f},
    {11,13,2,11,3.000000000e+00f},
    {17,1,6,12,-1.000000000e+00f},
    {20,1,3,6,2.000000000e+00f},
    {17,7,3,6,2.000000000e+00f},
    {1,17,18,3,-1.000000000e+00f},
    {1,18,18,1,3.000000000e+00f},
    {7,13,10,8,-1.000000000e+00f},
    {7,17,10,4,2.000000000e+00f},
    {6,18,10,6,-1.000000000e+00f},
    {6,20,10,2,3.000000000e+00f},
    {9,14,9,4,-1.000000000e+00f},
    {9,16,9,2,2.000000000e+00f},
    {1,1,6,12,-1.000000000e+00f},
    {1,1,3,6,2.000000000e+00f},
    {4,7,3,6,2.000000000e+00f},
    {19,4,5,12,-1.000000000e+00f},
    {19,8,5,4,3.000000000e+00f},
    {0,0,8,8,-1.000000000e+00f},
    {4,0,4,8,2.000000000e+00f},
    {3,5,19,3,-1.000000000e+00f},
    {3,6,19,1,3.000000000e+00f},
    {1,5,12,6,-1.000000000e+00f},
    {1,5,6,3,2.000000000e+00f},
    {7,8,6,3,2.000000000e+00f},
    {2,1,21,8,-1.000000000e+00f},
    {9,1,7,8,3.000000000e+00f},
    {4,1,16,8,-1.000000000e+00f},
    {4,5,16,4,2.000000000e+00f},
    {6,0,18,3,-1.000000000e+00f},
    {6,1,18,1,3.000000000e+00f},
    {4,4,10,14,-1.000000000e+00f},
    {4,11,10,7,2.000000000e+00f},
    {15,6,4,10,-1.000000000e+00f},
    {15,11,4,5,2.000000000e+00f},
    {3,18,18,3,-1.000000000e+00f},
    {9,18,6,3,3.000000000e+00f},
    {8,18,12,6,-1.000000000e+00f},
    {12,18,4,6,3.000000000e+00f},
    {3,15,6,9,-1.000000000e+00f},
    {6,15,3,9,2.000000000e+00f},
    {15,7,6,8,-1.000000000e+00f},
    {15,11,6,4,2.000000000e+00f},
    {3,7,6,8,-1.000000000e+00f},
    {3,11,6,4,2.000000000e+00f},
    {5,9,18,6,-1.000000000e+00f},
    {14,9,9,3,2.000000000e+00f},
    {5,12,9,3,2.000000000e+00f},
    {1,13,12,6,-1.000000000e+00f},
    {1,15,12,2,3.000000000e+00f},
    {14,15,10,6,-1.000000000e+00f},
    {14,17,10,2,3.000000000e+00f},
    {0,15,10,6,-1.000000000e+00f},
    {0,17,10,2,3.000000000e+00f},
    {15,13,6,9,-1.000000000e+00f},
    {15,16,6,3,3.000000000e+00f},
    {3,13,6,9,-1.000000000e+00f},
    {3,16,6,3,3.000000000e+00f},
    {9,5,8,8,-1.000000000e+00f},
    {9,5,4,8,2.000000000e+00f},
    {1,18,12,6,-1.000000000e+00f},
    {1,18,6,3,2.000000000e+00f},
    {7,21,6,3,2.000000000e+00f},
    {13,19,10,4,-1.000000000e+00f},
    {13,21,10,2,2.000000000e+00f},
    {1,19,10,4,-1.000000000e+00f},
    {1,21,10,2,2.000000000e+00f},
    {6,19,18,3,-1.000000000e+00f},
    {6,20,18,1,3.000000000e+00f},
    {8,14,4,10,-1.000000000e+00f},
    {8,19,4,5,2.000000000e+00f},
    {0,0,24,6,-1.000000000e+00f},
    {0,2,24,2,3.000000000e+00f},
    {0,1,6,9,-1.000000000e+00f},
    {0,4,6,3,3.000000000e+00f},
    {4,9,20,6,-1.000000000e+00f},
    {14,9,10,3,2.000000000e+00f},
    {4,12,10,3,2.000000000e+00f},
    {1,15,19,8,-1.000000000e+00f},
    {1,19,19,4,2.000000000e+00f},
    {14,0,10,6,-1.000000000e+00f},
    {14,2,10,2,3.000000000e+00f},
    {1,10,21,14,-1.000000000e+00f},
    {8,10,7,14,3.000000000e+00f},
    {10,10,8,8,-1.000000000e+00f},
    {10,10,4,8,2.000000000e+00f},
    {6,8,10,4,-1.000000000e+00f},
    {11,8,5,4,2.000000000e+00f},
    {10,5,4,9,-1.000000000e+00f},
    {10,5,2,9,2.000000000e+00f},
    {7,5,6,10,-1.000000000e+00f},
    {9,5,2,10,3.000000000e+00f},
    {14,4,4,13,-1.000000000e+00f},
    {14,4,2,13,2.000000000e+00f},
    {6,4,4,13,-1.000000000e+00f},
    {8,4,2,13,2.000000000e+00f},
    {8,7,9,6,-1.000000000e+00f},
    {11,7,3,6,3.000000000e+00f},
    {3,6,16,6,-1.000000000e+00f},
    {3,6,8,3,2.000000000e+00f},
    {11,9,8,3,2.000000000e+00f},
    {5,4,16,14,-1.000000000e+00f},
    {13,4,8,7,2.000000000e+00f},
    {5,11,8,7,2.000000000e+00f},
    {0,0,24,4,-1.000000000e+00f},
    {0,0,12,2,2.000000000e+00f},
    {12,2,12,2,2.000000000e+00f},
    {9,1,9,6,-1.000000000e+00f},
    {12,1,3,6,3.000000000e+00f},
    {4,1,14,4,-1.000000000e+00f},
    {11,1,7,4,2.000000000e+00f},
    {10,14,7,9,-1.000000000e+00f},
    {10,17,7,3,3.000000000e+00f},
    {8,3,8,10,-1.000000000e+00f},
    {8,3,4,5,2.000000000e+00f},
    {12,8,4,5,2.000000000e+00f},
    {7,3,12,5,-1.000000000e+00f},
    {11,3,4,5,3.000000000e+00f},
    {8,2,4,13,-1.000000000e+00f},
    {10,2,2,13,2.000000000e+00f},
    {11,2,3,19,-1.000000000e+00f},
    {12,2,1,19,3.000000000e+00f},
    {7,7,9,6,-1.000000000e+00f},
    {10,7,3,6,3.000000000e+00f},
    {4,22,20,2,-1.000000000e+00f},
    {4,22,10,2,2.000000000e+00f},
    {0,16,24,4,-1.000000000e+00f},
    {0,16,12,2,2.000000000e+00f},
    {12,18,12,2,2.000000000e+00f},
    {7,3,12,5,-1.000000000e+00f},
    {11,3,4,5,3.000000000e+00f},
    {1,10,8,14,-1.000000000e+00f},
    {1,10,4,7,2.000000000e+00f},
    {5,17,4,7,2.000000000e+00f},
    {11,16,6,6,-1.000000000e+00f},
    {11,19,6,3,2.000000000e+00f},
    {6,0,10,24,-1.000000000e+00f},
    {6,0,5,12,2.000000000e+00f},
    {11,12,5,12,2.000000000e+00f},
    {7,5,14,14,-1.000000000e+00f},
    {14,5,7,7,2.000000000e+00f},
    {7,12,7,7,2.000000000e+00f},
    {7,8,10,8,-1.000000000e+00f},
    {7,8,5,4,2.000000000e+00f},
    {12,12,5,4,2.000000000e+00f},
    {9,1,9,6,-1.000000000e+00f},
    {12,1,3,6,3.000000000e+00f},
    {0,6,24,3,-1.000000000e+00f},
    {12,6,12,3,2.000000000e+00f},
    {7,3,12,5,-1.000000000e+00f},
    {11,3,4,5,3.000000000e+00f},
    {1,13,22,4,-1.000000000e+00f},
    {1,13,11,2,2.000000000e+00f},
    {12,15,11,2,2.000000000e+00f},
    {9,12,12,6,-1.000000000e+00f},
    {9,14,12,2,3.000000000e+00f},
    {0,5,9,6,-1.000000000e+00f},
    {0,7,9,2,3.000000000e+00f},
    {1,5,23,6,-1.000000000e+00f},
    {1,7,23,2,3.000000000e+00f},
    {1,6,19,12,-1.000000000e+00f},
    {1,10,19,4,3.000000000e+00f},
    {9,1,6,21,-1.000000000e+00f},
    {9,8,6,7,3.000000000e+00f},
    {3,19,18,3,-1.000000000e+00f},
    {9,19,6,3,3.000000000e+00f},
    {9,14,6,9,-1.000000000e+00f},
    {11,14,2,9,3.000000000e+00f},
    {9,6,4,12,-1.000000000e+00f},
    {11,6,2,12,2.000000000e+00f},
    {16,0,6,9,-1.000000000e+00f},
    {18,0,2,9,3.000000000e+00f},
    {2,0,6,9,-1.000000000e+00f},
    {4,0,2,9,3.000000000e+00f},
    {13,1,4,22,-1.000000000e+00f},
    {15,1,2,11,2.000000000e+00f},
    {13,12,2,11,2.000000000e+00f},
    {1,8,8,12,-1.000000000e+00f},
    {1,14,8,6,2.000000000e+00f},
    {14,7,7,9,-1.000000000e+00f},
    {14,10,7,3,3.000000000e+00f},
    {3,12,18,4,-1.000000000e+00f},
    {3,12,9,2,2.000000000e+00f},
    {12,14,9,2,2.000000000e+00f},
    {13,1,4,22,-1.000000000e+00f},
    {15,1,2,11,2.000000000e+00f},
    {13,12,2,11,2.000000000e+00f},
    {7,1,4,22,-1.000000000e+00f},
    {7,1,2,11,2.000000000e+00f},
    {9,12,2,11,2.000000000e+00f},
    {4,7,20,4,-1.000000000e+00f},
    {14,7,10,2,2.000000000e+00f},
    {4,9,10,2,2.000000000e+00f},
    {9,10,6,7,-1.000000000e+00f},
    {12,10,3,7,2.000000000e+00f},
    {7,7,10,4,-1.000000000e+00f},
    {7,7,5,4,2.000000000e+00f},
    {0,3,4,15,-1.000000000e+00f},
    {0,8,4,5,3.000000000e+00f},
    {15,0,8,12,-1.000000000e+00f},
    {19,0,4,6,2.000000000e+00f},
    {15,6,4,6,2.000000000e+00f},
    {1,0,8,12,-1.000000000e+00f},
    {1,0,4,6,2.000000000e+00f},
    {5,6,4,6,2.000000000e+00f},
    {14,5,6,16,-1.000000000e+00f},
    {16,5,2,16,3.000000000e+00f},
    {4,5,6,16,-1.000000000e+00f},
    {6,5,2,16,3.000000000e+00f},
    {15,0,6,16,-1.000000000e+00f},
    {17,0,2,16,3.000000000e+00f},
    {3,0,6,16,-1.000000000e+00f},
    {5,0,2,16,3.000000000e+00f},
    {0,2,24,3,-1.000000000e+00f},
    {0,3,24,1,3.000000000e+00f},
    {7,1,10,4,-1.000000000e+00f},
    {7,3,10,2,2.000000000e+00f},
    {1,0,23,8,-1.000000000e+00f},
    {1,4,23,4,2.000000000e+00f},
    {1,17,19,3,-1.000000000e+00f},
    {1,18,19,1,3.000000000e+00f},
    {6,18,18,2,-1.000000000e+00f},
    {6,19,18,1,2.000000000e+00f},
    {1,17,9,6,-1.000000000e+00f},
    {1,19,9,2,3.000000000e+00f},
    {15,15,6,9,-1.000000000e+00f},
    {15,18,6,3,3.000000000e+00f},
    {3,15,6,9,-1.000000000e+00f},
    {3,18,6,3,3.000000000e+00f},
    {4,14,20,6,-1.000000000e+00f},
    {4,17,20,3,2.000000000e+00f},
    {0,10,6,14,-1.000000000e+00f},
    {0,10,3,7,2.000000000e+00f},
    {3,17,3,7,2.000000000e+00f},
    {6,18,18,3,-1.000000000e+00f},
    {6,19,18,1,3.000000000e+00f},
    {4,12,9,7,-1.000000000e+00f},
    {7,12,3,7,3.000000000e+00f},
    {6,10,18,5,-1.000000000e+00f},
    {12,10,6,5,3.000000000e+00f},
    {0,10,18,5,-1.000000000e+00f},
    {6,10,6,5,3.000000000e+00f},
    {3,2,18,9,-1.000000000e+00f},
    {9,2,6,9,3.000000000e+00f},
    {4,6,10,10,-1.000000000e+00f},
    {4,6,5,5,2.000000000e+00f},
    {9,11,5,5,2.000000000e+00f},
    {20,14,4,9,-1.000000000e+00f},
    {20,14,2,9,2.000000000e+00f},
    {0,14,4,9,-1.000000000e+00f},
    {2,14,2,9,2.000000000e+00f},
    {11,1,4,20,-1.000000000e+00f},
    {13,1,2,10,2.000000000e+00f},
    {11,11,2,10,2.000000000e+00f},
    {6,21,12,3,-1.000000000e+00f},
    {12,21,6,3,2.000000000e+00f},
    {11,1,4,20,-1.000000000e+00f},
    {13,1,2,10,2.000000000e+00f},
    {11,11,2,10,2.000000000e+00f},
    {1,16,10,8,-1.000000000e+00f},
    {1,16,5,4,2.000000000e+00f},
    {6,20,5,4,2.000000000e+00f},
    {11,1,4,20,-1.000000000e+00f},
    {13,1,2,10,2.000000000e+00f},
    {11,11,2,10,2.000000000e+00f},
    {1,0,3,19,-1.000000000e+00f},
    {2,0,1,19,3.000000000e+00f},
    {11,1,4,20,-1.000000000e+00f},
    {13,1,2,10,2.000000000e+00f},
    {11,11,2,10,2.000000000e+00f},
    {0,1,6,9,-1.000000000e+00f},
    {2,1,2,9,3.000000000e+00f},
    {3,7,19,4,-1.000000000e+00f},
    {3,9,19,2,2.000000000e+00f},
    {7,14,9,6,-1.000000000e+00f},
    {7,16,9,2,3.000000000e+00f},
    {17,1,7,6,-1.000000000e+00f},
    {17,4,7,3,2.000000000e+00f},
    {5,0,14,8,-1.000000000e+00f},
    {5,4,14,4,2.000000000e+00f},
    {16,1,8,6,-1.000000000e+00f},
    {16,4,8,3,2.000000000e+00f},
    {0,1,8,6,-1.000000000e+00f},
    {0,4,8,3,2.000000000e+00f},
    {6,0,18,4,-1.000000000e+00f},
    {15,0,9,2,2.000000000e+00f},
    {6,2,9,2,2.000000000e+00f},
    {0,14,9,6,-1.000000000e+00f},
    {0,16,9,2,3.000000000e+00f},
    {3,7,18,8,-1.000000000e+00f},
    {9,7,6,8,3.000000000e+00f},
    {2,11,6,9,-1.000000000e+00f},
    {4,11,2,9,3.000000000e+00f},
    {10,5,6,9,-1.000000000e+00f},
    {12,5,2,9,3.000000000e+00f},
    {10,6,4,18,-1.000000000e+00f},
    {10,6,2,9,2.000000000e+00f},
    {12,15,2,9,2.000000000e+00f},
    {11,1,4,20,-1.000000000e+00f},
    {13,1,2,10,2.000000000e+00f},
    {11,11,2,10,2.000000000e+00f},
    {9,1,4,20,-1.000000000e+00f},
    {9,1,2,10,2.000000000e+00f},
    {11,11,2,10,2.000000000e+00f},
    {5,9,18,6,-1.000000000e+00f},
    {14,9,9,3,2.000000000e+00f},
    {5,12,9,3,2.000000000e+00f},
    {6,4,6,9,-1.000000000e+00f},
    {8,4,2,9,3.000000000e+00f},
    {10,16,8,6,-1.000000000e+00f},
    {10,16,4,6,2.000000000e+00f},
    {0,0,18,8,-1.000000000e+00f},
    {0,0,9,4,2.000000000e+00f},
    {9,4,9,4,2.000000000e+00f},
    {6,5,14,12,-1.000000000e+00f},
    {13,5,7,6,2.000000000e+00f},
    {6,11,7,6,2.000000000e+00f},
    {4,3,15,7,-1.000000000e+00f},
    {9,3,5,7,3.000000000e+00f},
    {14,12,10,6,-1.000000000e+00f},
    {14,14,10,2,3.000000000e+00f},
    {0,11,4,10,-1.000000000e+00f},
    {0,16,4,5,2.000000000e+00f},
    {1,10,22,3,-1.000000000e+00f},
    {1,11,22,1,3.000000000e+00f},
    {8,9,6,10,-1.000000000e+00f},
    {10,9,2,10,3.000000000e+00f},
    {13,2,6,12,-1.000000000e+00f},
    {16,2,3,6,2.000000000e+00f},
    {13,8,3,6,2.000000000e+00f},
    {10,6,4,18,-1.000000000e+00f},
    {10,6,2,9,2.000000000e+00f},
    {12,15,2,9,2.000000000e+00f},
    {7,8,10,16,-1.000000000e+00f},
    {12,8,5,8,2.000000000e+00f},
    {7,16,5,8,2.000000000e+00f},
    {8,1,8,12,-1.000000000e+00f},
    {8,1,4,6,2.000000000e+00f},
    {12,7,4,6,2.000000000e+00f},
    {7,1,12,14,-1.000000000e+00f},
    {13,1,6,7,2.000000000e+00f},
    {7,8,6,7,2.000000000e+00f},
    {2,14,12,6,-1.000000000e+00f},
    {2,16,12,2,3.000000000e+00f},
    {11,16,6,6,-1.000000000e+00f},
    {11,19,6,3,2.000000000e+00f},
    {7,16,6,6,-1.000000000e+00f},
    {7,19,6,3,2.000000000e+00f},
    {13,4,4,10,-1.000000000e+00f},
    {13,4,2,10,2.000000000e+00f},
    {0,19,19,3,-1.000000000e+00f},
    {0,20,19,1,3.000000000e+00f},
    {12,8,6,8,-1.000000000e+00f},
    {12,12,6,4,2.000000000e+00f},
    {8,1,8,22,-1.000000000e+00f},
    {8,12,8,11,2.000000000e+00f},
    {12,8,6,8,-1.000000000e+00f},
    {12,12,6,4,2.000000000e+00f},
    {6,8,6,8,-1.000000000e+00f},
    {6,12,6,4,2.000000000e+00f},
    {14,5,6,9,-1.000000000e+00f},
    {14,8,6,3,3.000000000e+00f},
    {0,6,24,4,-1.000000000e+00f},
    {0,8,24,2,2.000000000e+00f},
    {14,12,10,6,-1.000000000e+00f},
    {14,14,10,2,3.000000000e+00f},
    {0,12,10,6,-1.000000000e+00f},
    {0,14,10,2,3.000000000e+00f},
    {4,6,19,3,-1.000000000e+00f},
    {4,7,19,1,3.000000000e+00f},
    {1,6,19,3,-1.000000000e+00f},
    {1,7,19,1,3.000000000e+00f},
    {4,0,16,9,-1.000000000e+00f},
    {4,3,16,3,3.000000000e+00f},
    {0,1,24,5,-1.000000000e+00f},
    {8,1,8,5,3.000000000e+00f},
    {3,6,6,15,-1.000000000e+00f},
    {3,11,6,5,3.000000000e+00f},
    {9,6,6,9,-1.000000000e+00f},
    {11,6,2,9,3.000000000e+00f},
    {0,17,18,3,-1.000000000e+00f},
    {0,18,18,1,3.000000000e+00f},
    {6,22,18,2,-1.000000000e+00f},
    {6,23,18,1,2.000000000e+00f},
    {2,12,6,9,-1.000000000e+00f},
    {2,15,6,3,3.000000000e+00f},
    {18,12,6,9,-1.000000000e+00f},
    {18,15,6,3,3.000000000e+00f},
    {0,12,6,9,-1.000000000e+00f},
    {0,15,6,3,3.000000000e+00f},
    {11,14,4,10,-1.000000000e+00f},
    {11,19,4,5,2.000000000e+00f},
    {9,6,6,16,-1.000000000e+00f},
    {9,14,6,8,2.000000000e+00f},
    {7,7,10,10,-1.000000000e+00f},
    {7,12,10,5,2.000000000e+00f},
    {1,3,6,13,-1.000000000e+00f},
    {3,3,2,13,3.000000000e+00f},
    {18,1,6,13,-1.000000000e+00f},
    {18,1,3,13,2.000000000e+00f},
    {5,1,6,9,-1.000000000e+00f},
    {7,1,2,9,3.000000000e+00f},
    {18,2,6,11,-1.000000000e+00f},
    {18,2,3,11,2.000000000e+00f},
    {0,2,6,11,-1.000000000e+00f},
    {3,2,3,11,2.000000000e+00f},
    {9,12,15,6,-1.000000000e+00f},
    {9,14,15,2,3.000000000e+00f},
    {2,2,20,3,-1.000000000e+00f},
    {2,3,20,1,3.000000000e+00f},
    {10,6,4,9,-1.000000000e+00f},
    {10,6,2,9,2.000000000e+00f},
    {5,6,12,14,-1.000000000e+00f},
    {5,6,6,7,2.000000000e+00f},
    {11,13,6,7,2.000000000e+00f},
    {9,0,6,9,-1.000000000e+00f},
    {11,0,2,9,3.000000000e+00f},
    {7,0,9,6,-1.000000000e+00f},
    {10,0,3,6,3.000000000e+00f},
    {10,6,6,9,-1.000000000e+00f},
    {12,6,2,9,3.000000000e+00f},
    {4,1,12,20,-1.000000000e+00f},
    {4,1,6,10,2.000000000e+00f},
    {10,11,6,10,2.000000000e+00f},
    {6,7,18,3,-1.000000000e+00f},
    {6,7,9,3,2.000000000e+00f},
    {0,7,18,3,-1.000000000e+00f},
    {9,7,9,3,2.000000000e+00f},
    {3,20,18,3,-1.000000000e+00f},
    {9,20,6,3,3.000000000e+00f},
    {9,6,6,9,-1.000000000e+00f},
    {11,6,2,9,3.000000000e+00f},
    {6,2,12,15,-1.000000000e+00f},
    {10,2,4,15,3.000000000e+00f},
    {2,3,18,3,-1.000000000e+00f},
    {2,4,18,1,3.000000000e+00f},
    {19,4,4,18,-1.000000000e+00f},
    {21,4,2,9,2.000000000e+00f},
    {19,13,2,9,2.000000000e+00f},
    {0,1,19,3,-1.000000000e+00f},
    {0,2,19,1,3.000000000e+00f},
    {5,0,15,4,-1.000000000e+00f},
    {5,2,15,2,2.000000000e+00f},
    {5,2,14,5,-1.000000000e+00f},
    {12,2,7,5,2.000000000e+00f},
    {1,2,22,14,-1.000000000e+00f},
    {1,2,11,14,2.000000000e+00f},
    {8,15,6,9,-1.000000000e+00f},
    {10,15,2,9,3.000000000e+00f},
    {6,17,18,3,-1.000000000e+00f},
    {6,18,18,1,3.000000000e+00f},
    {9,6,3,18,-1.000000000e+00f},
    {9,12,3,6,3.000000000e+00f},
    {2,0,20,3,-1.000000000e+00f},
    {2,1,20,1,3.000000000e+00f},
    {5,4,5,12,-1.000000000e+00f},
    {5,8,5,4,3.000000000e+00f},
    {8,6,12,5,-1.000000000e+00f},
    {12,6,4,5,3.000000000e+00f},
    {9,12,6,12,-1.000000000e+00f},
    {9,12,3,6,2.000000000e+00f},
    {12,18,3,6,2.000000000e+00f},
    {14,14,8,10,-1.000000000e+00f},
    {18,14,4,5,2.000000000e+00f},
    {14,19,4,5,2.000000000e+00f},
    {2,14,8,10,-1.000000000e+00f},
    {2,14,4,5,2.000000000e+00f},
    {6,19,4,5,2.000000000e+00f},
    {10,18,12,6,-1.000000000e+00f},
    {16,18,6,3,2.000000000e+00f},
    {10,21,6,3,2.000000000e+00f},
    {1,3,6,9,-1.000000000e+00f},
    {1,6,6,3,3.000000000e+00f},
    {11,3,3,20,-1.000000000e+00f},
    {12,3,1,20,3.000000000e+00f},
    {4,6,14,6,-1.000000000e+00f},
    {4,6,7,3,2.000000000e+00f},
    {11,9,7,3,2.000000000e+00f},
    {6,5,12,13,-1.000000000e+00f},
    {10,5,4,13,3.000000000e+00f},
    {5,4,4,15,-1.000000000e+00f},
    {5,9,4,5,3.000000000e+00f},
    {9,16,15,4,-1.000000000e+00f},
    {14,16,5,4,3.000000000e+00f},
    {7,8,6,14,-1.000000000e+00f},
    {7,8,3,7,2.000000000e+00f},
    {10,15,3,7,2.000000000e+00f},
    {7,6,10,6,-1.000000000e+00f},
    {7,8,10,2,3.000000000e+00f},
    {2,5,18,3,-1.000000000e+00f},
    {2,6,18,1,3.000000000e+00f},
    {5,1,15,8,-1.000000000e+00f},
    {5,5,15,4,2.000000000e+00f},
    {7,1,8,18,-1.000000000e+00f},
    {7,10,8,9,2.000000000e+00f},
    {0,10,24,3,-1.000000000e+00f},
    {0,11,24,1,3.000000000e+00f},
    {0,2,6,13,-1.000000000e+00f},
    {2,2,2,13,3.000000000e+00f},
    {16,0,8,10,-1.000000000e+00f},
    {20,0,4,5,2.000000000e+00f},
    {16,5,4,5,2.000000000e+00f},
    {5,1,10,9,-1.000000000e+00f},
    {5,4,10,3,3.000000000e+00f},
    {5,6,18,3,-1.000000000e+00f},
    {5,7,18,1,3.000000000e+00f},
    {0,1,24,3,-1.000000000e+00f},
    {0,2,24,1,3.000000000e+00f},
    {11,4,6,11,-1.000000000e+00f},
    {13,4,2,11,3.000000000e+00f},
    {0,0,8,10,-1.000000000e+00f},
    {0,0,4,5,2.000000000e+00f},
    {4,5,4,5,2.000000000e+00f},
    {4,16,18,3,-1.000000000e+00f},
    {4,17,18,1,3.000000000e+00f},
    {2,16,18,3,-1.000000000e+00f},
    {2,17,18,1,3.000000000e+00f},
    {3,0,18,10,-1.000000000e+00f},
    {12,0,9,5,2.000000000e+00f},
    {3,5,9,5,2.000000000e+00f},
    {2,3,20,21,-1.000000000e+00f},
    {12,3,10,21,2.000000000e+00f},
    {6,7,14,3,-1.000000000e+00f},
    {6,7,7,3,2.000000000e+00f},
    {0,9,12,6,-1.000000000e+00f},
    {0,9,6,3,2.000000000e+00f},
    {6,12,6,3,2.000000000e+00f},
    {3,14,21,4,-1.000000000e+00f},
    {10,14,7,4,3.000000000e+00f},
    {0,14,21,4,-1.000000000e+00f},
    {7,14,7,4,3.000000000e+00f},
    {5,21,18,3,-1.000000000e+00f},
    {11,21,6,3,3.000000000e+00f},
    {1,21,18,3,-1.000000000e+00f},
    {7,21,6,3,3.000000000e+00f},
    {19,4,4,18,-1.000000000e+00f},
    {21,4,2,9,2.000000000e+00f},
    {19,13,2,9,2.000000000e+00f},
    {3,7,18,3,-1.000000000e+00f},
    {3,8,18,1,3.000000000e+00f},
    {19,4,4,18,-1.000000000e+00f},
    {21,4,2,9,2.000000000e+00f},
    {19,13,2,9,2.000000000e+00f},
    {7,15,10,6,-1.000000000e+00f},
    {7,17,10,2,3.000000000e+00f},
    {9,13,11,9,-1.000000000e+00f},
    {9,16,11,3,3.000000000e+00f},
    {0,6,4,10,-1.000000000e+00f},
    {0,11,4,5,2.000000000e+00f},
    {15,16,9,6,-1.000000000e+00f},
    {15,18,9,2,3.000000000e+00f},
    {1,5,4,18,-1.000000000e+00f},
    {1,5,2,9,2.000000000e+00f},
    {3,14,2,9,2.000000000e+00f},
    {9,8,8,10,-1.000000000e+00f},
    {13,8,4,5,2.000000000e+00f},
    {9,13,4,5,2.000000000e+00f},
    {7,8,8,10,-1.000000000e+00f},
    {7,8,4,5,2.000000000e+00f},
    {11,13,4,5,2.000000000e+00f},
    {9,8,12,5,-1.000000000e+00f},
    {13,8,4,5,3.000000000e+00f},
    {7,8,9,7,-1.000000000e+00f},
    {10,8,3,7,3.000000000e+00f},
    {9,8,12,5,-1.000000000e+00f},
    {13,8,4,5,3.000000000e+00f},
    {7,6,9,7,-1.000000000e+00f},
    {10,6,3,7,3.000000000e+00f},
    {9,8,12,5,-1.000000000e+00f},
    {13,8,4,5,3.000000000e+00f},
    {10,5,4,18,-1.000000000e+00f},
    {10,11,4,6,3.000000000e+00f},
    {5,5,14,12,-1.000000000e+00f},
    {5,11,14,6,2.000000000e+00f},
    {0,1,11,4,-1.000000000e+00f},
    {0,3,11,2,2.000000000e+00f},
    {9,10,6,10,-1.000000000e+00f},
    {11,10,2,10,3.000000000e+00f},
    {2,17,11,6,-1.000000000e+00f},
    {2,19,11,2,3.000000000e+00f},
    {15,16,9,6,-1.000000000e+00f},
    {15,18,9,2,3.000000000e+00f},
    {1,10,18,2,-1.000000000e+00f},
    {1,11,18,1,2.000000000e+00f},
    {6,4,12,13,-1.000000000e+00f},
    {10,4,4,13,3.000000000e+00f},
    {0,18,18,3,-1.000000000e+00f},
    {0,19,18,1,3.000000000e+00f},
    {6,18,18,3,-1.000000000e+00f},
    {6,19,18,1,3.000000000e+00f},
    {0,16,9,6,-1.000000000e+00f},
    {0,18,9,2,3.000000000e+00f},
    {13,15,9,6,-1.000000000e+00f},
    {13,17,9,2,3.000000000e+00f},
    {2,15,9,6,-1.000000000e+00f},
    {2,17,9,2,3.000000000e+00f},
    {13,1,6,16,-1.000000000e+00f},
    {13,1,3,16,2.000000000e+00f},
    {5,1,6,16,-1.000000000e+00f},
    {8,1,3,16,2.000000000e+00f},
    {11,5,6,10,-1.000000000e+00f},
    {13,5,2,10,3.000000000e+00f},
    {7,5,6,10,-1.000000000e+00f},
    {9,5,2,10,3.000000000e+00f},
    {10,0,6,24,-1.000000000e+00f},
    {12,0,2,24,3.000000000e+00f},
    {3,4,4,20,-1.000000000e+00f},
    {3,4,2,10,2.000000000e+00f},
    {5,14,2,10,2.000000000e+00f},
    {14,0,6,9,-1.000000000e+00f},
    {16,0,2,9,3.000000000e+00f},
    {4,0,6,9,-1.000000000e+00f},
    {6,0,2,9,3.000000000e+00f},
    {4,5,18,5,-1.000000000e+00f},
    {10,5,6,5,3.000000000e+00f},
    {5,6,6,9,-1.000000000e+00f},
    {7,6,2,9,3.000000000e+00f},
    {7,2,15,8,-1.000000000e+00f},
    {12,2,5,8,3.000000000e+00f},
    {2,2,15,8,-1.000000000e+00f},
    {7,2,5,8,3.000000000e+00f},
    {10,0,4,9,-1.000000000e+00f},
    {10,0,2,9,2.000000000e+00f},
    {3,4,6,12,-1.000000000e+00f},
    {3,4,3,6,2.000000000e+00f},
    {6,10,3,6,2.000000000e+00f},
    {16,0,8,18,-1.000000000e+00f},
    {16,0,4,18,2.000000000e+00f},
    {0,0,8,18,-1.000000000e+00f},
    {4,0,4,18,2.000000000e+00f},
    {0,7,24,6,-1.000000000e+00f},
    {0,9,24,2,3.000000000e+00f},
    {4,7,14,3,-1.000000000e+00f},
    {11,7,7,3,2.000000000e+00f},
    {10,8,8,15,-1.000000000e+00f},
    {10,8,4,15,2.000000000e+00f},
    {7,0,10,14,-1.000000000e+00f},
    {12,0,5,14,2.000000000e+00f},
    {13,10,8,10,-1.000000000e+00f},
    {17,10,4,5,2.000000000e+00f},
    {13,15,4,5,2.000000000e+00f},
    {3,0,4,9,-1.000000000e+00f},
    {5,0,2,9,2.000000000e+00f},
    {16,1,6,8,-1.000000000e+00f},
    {16,1,3,8,2.000000000e+00f},
    {2,1,6,8,-1.000000000e+00f},
    {5,1,3,8,2.000000000e+00f},
    {3,6,18,12,-1.000000000e+00f},
    {3,10,18,4,3.000000000e+00f},
    {4,12,16,4,-1.000000000e+00f},
    {4,14,16,2,2.000000000e+00f},
    {4,9,16,15,-1.000000000e+00f},
    {4,14,16,5,3.000000000e+00f},
    {3,10,8,10,-1.000000000e+00f},
    {3,10,4,5,2.000000000e+00f},
    {7,15,4,5,2.000000000e+00f},
    {8,18,16,6,-1.000000000e+00f},
    {16,18,8,3,2.000000000e+00f},
    {8,21,8,3,2.000000000e+00f},
    {2,16,12,5,-1.000000000e+00f},
    {6,16,4,5,3.000000000e+00f},
    {14,14,9,4,-1.000000000e+00f},
    {14,16,9,2,2.000000000e+00f},
    {7,14,9,6,-1.000000000e+00f},
    {7,16,9,2,3.000000000e+00f},
    {4,10,16,12,-1.000000000e+00f},
    {4,14,16,4,3.000000000e+00f},
    {0,13,19,6,-1.000000000e+00f},
    {0,15,19,2,3.000000000e+00f},
    {10,13,9,6,-1.000000000e+00f},
    {10,15,9,2,3.000000000e+00f},
    {5,0,3,23,-1.000000000e+00f},
    {6,0,1,23,3.000000000e+00f},
    {0,8,24,6,-1.000000000e+00f},
    {0,10,24,2,3.000000000e+00f},
    {0,5,5,12,-1.000000000e+00f},
    {0,9,5,4,3.000000000e+00f},
    {3,0,19,18,-1.000000000e+00f},
    {3,9,19,9,2.000000000e+00f},
    {9,11,6,12,-1.000000000e+00f},
    {9,11,3,6,2.000000000e+00f},
    {12,17,3,6,2.000000000e+00f},
    {0,5,24,8,-1.000000000e+00f},
    {12,5,12,4,2.000000000e+00f},
    {0,9,12,4,2.000000000e+00f},
    {6,18,9,4,-1.000000000e+00f},
    {6,20,9,2,2.000000000e+00f},
    {8,8,10,6,-1.000000000e+00f},
    {8,10,10,2,3.000000000e+00f},
    {2,7,20,3,-1.000000000e+00f},
    {2,8,20,1,3.000000000e+00f},
    {12,0,7,20,-1.000000000e+00f},
    {12,10,7,10,2.000000000e+00f},
    {5,0,7,20,-1.000000000e+00f},
    {5,10,7,10,2.000000000e+00f},
    {14,2,2,18,-1.000000000e+00f},
    {14,11,2,9,2.000000000e+00f},
    {5,8,10,12,-1.000000000e+00f},
    {10,8,5,12,2.000000000e+00f},
    {6,9,12,8,-1.000000000e+00f},
    {12,9,6,4,2.000000000e+00f},
    {6,13,6,4,2.000000000e+00f},
    {7,7,3,14,-1.000000000e+00f},
    {7,14,3,7,2.000000000e+00f},
    {11,2,12,16,-1.000000000e+00f},
    {17,2,6,8,2.000000000e+00f},
    {11,10,6,8,2.000000000e+00f},
    {7,0,6,9,-1.000000000e+00f},
    {9,0,2,9,3.000000000e+00f},
    {13,14,9,4,-1.000000000e+00f},
    {13,16,9,2,2.000000000e+00f},
    {0,12,22,4,-1.000000000e+00f},
    {0,12,11,2,2.000000000e+00f},
    {11,14,11,2,2.000000000e+00f},
    {1,12,22,6,-1.000000000e+00f},
    {12,12,11,3,2.000000000e+00f},
    {1,15,11,3,2.000000000e+00f},
    {6,6,9,6,-1.000000000e+00f},
    {9,6,3,6,3.000000000e+00f},
    {10,0,4,9,-1.000000000e+00f},
    {10,0,2,9,2.000000000e+00f},
    {3,8,18,7,-1.000000000e+00f},
    {9,8,6,7,3.000000000e+00f},
    {0,6,24,6,-1.000000000e+00f},
    {0,8,24,2,3.000000000e+00f},
    {0,11,24,10,-1.000000000e+00f},
    {8,11,8,10,3.000000000e+00f},
    {3,3,18,21,-1.000000000e+00f},
    {9,3,6,21,3.000000000e+00f},
    {7,12,4,10,-1.000000000e+00f},
    {9,12,2,10,2.000000000e+00f},
    {10,16,10,8,-1.000000000e+00f},
    {15,16,5,4,2.000000000e+00f},
    {10,20,5,4,2.000000000e+00f},
    {8,6,6,9,-1.000000000e+00f},
    {10,6,2,9,3.000000000e+00f},
    {12,10,6,12,-1.000000000e+00f},
    {15,10,3,6,2.000000000e+00f},
    {12,16,3,6,2.000000000e+00f},
    {6,10,6,12,-1.000000000e+00f},
    {6,10,3,6,2.000000000e+00f},
    {9,16,3,6,2.000000000e+00f},
    {16,12,6,12,-1.000000000e+00f},
    {19,12,3,6,2.000000000e+00f},
    {16,18,3,6,2.000000000e+00f},
    {2,12,6,12,-1.000000000e+00f},
    {2,12,3,6,2.000000000e+00f},
    {5,18,3,6,2.000000000e+00f},
    {10,15,6,9,-1.000000000e+00f},
    {12,15,2,9,3.000000000e+00f},
    {8,15,6,9,-1.000000000e+00f},
    {10,15,2,9,3.000000000e+00f},
    {14,20,10,4,-1.000000000e+00f},
    {14,20,5,4,2.000000000e+00f},
    {0,20,10,4,-1.000000000e+00f},
    {5,20,5,4,2.000000000e+00f},
    {11,17,9,6,-1.000000000e+00f},
    {11,19,9,2,3.000000000e+00f},
    {3,2,14,4,-1.000000000e+00f},
    {3,4,14,2,2.000000000e+00f},
    {10,1,10,4,-1.000000000e+00f},
    {10,3,10,2,2.000000000e+00f},
    {0,15,10,4,-1.000000000e+00f},
    {5,15,5,4,2.000000000e+00f},
    {19,2,3,19,-1.000000000e+00f},
    {20,2,1,19,3.000000000e+00f},
    {4,12,9,8,-1.000000000e+00f},
    {7,12,3,8,3.000000000e+00f},
    {4,7,5,12,-1.000000000e+00f},
    {4,11,5,4,3.000000000e+00f},
    {0,1,24,3,-1.000000000e+00f},
    {8,1,8,3,3.000000000e+00f},
    {6,8,12,4,-1.000000000e+00f},
    {6,10,12,2,2.000000000e+00f},
    {19,3,4,10,-1.000000000e+00f},
    {19,3,2,10,2.000000000e+00f},
    {0,6,9,6,-1.000000000e+00f},
    {3,6,3,6,3.000000000e+00f},
    {18,0,6,22,-1.000000000e+00f},
    {20,0,2,22,3.000000000e+00f},
    {0,0,6,22,-1.000000000e+00f},
    {2,0,2,22,3.000000000e+00f},
    {5,15,19,3,-1.000000000e+00f},
    {5,16,19,1,3.000000000e+00f},
    {10,7,4,15,-1.000000000e+00f},
    {10,12,4,5,3.000000000e+00f},
    {9,6,6,9,-1.000000000e+00f},
    {11,6,2,9,3.000000000e+00f},
    {0,21,18,3,-1.000000000e+00f},
    {0,22,18,1,3.000000000e+00f},
    {7,3,10,15,-1.000000000e+00f},
    {7,8,10,5,3.000000000e+00f},
    {1,7,18,3,-1.000000000e+00f},
    {1,8,18,1,3.000000000e+00f},
    {8,2,9,6,-1.000000000e+00f},
    {11,2,3,6,3.000000000e+00f},
    {0,10,24,14,-1.000000000e+00f},
    {0,17,24,7,2.000000000e+00f},
    {13,9,8,10,-1.000000000e+00f},
    {17,9,4,5,2.000000000e+00f},
    {13,14,4,5,2.000000000e+00f},
    {10,5,4,9,-1.000000000e+00f},
    {12,5,2,9,2.000000000e+00f},
    {13,9,8,10,-1.000000000e+00f},
    {17,9,4,5,2.000000000e+00f},
    {13,14,4,5,2.000000000e+00f},
    {7,11,10,10,-1.000000000e+00f},
    {7,11,5,5,2.000000000e+00f},
    {12,16,5,5,2.000000000e+00f},
    {4,13,18,4,-1.000000000e+00f},
    {13,13,9,2,2.000000000e+00f},
    {4,15,9,2,2.000000000e+00f},
    {0,0,19,2,-1.000000000e+00f},
    {0,1,19,1,2.000000000e+00f},
    {0,18,24,6,-1.000000000e+00f},
    {8,18,8,6,3.000000000e+00f},
    {6,4,8,16,-1.000000000e+00f},
    {6,12,8,8,2.000000000e+00f},
    {7,8,10,4,-1.000000000e+00f},
    {7,10,10,2,2.000000000e+00f},
    {0,3,6,9,-1.000000000e+00f},
    {0,6,6,3,3.000000000e+00f},
    {13,15,7,9,-1.000000000e+00f},
    {13,18,7,3,3.000000000e+00f},
    {3,18,12,6,-1.000000000e+00f},
    {3,18,6,3,2.000000000e+00f},
    {9,21,6,3,2.000000000e+00f},
    {12,14,6,9,-1.000000000e+00f},
    {12,17,6,3,3.000000000e+00f},
    {2,15,15,8,-1.000000000e+00f},
    {2,19,15,4,2.000000000e+00f},
    {9,6,6,16,-1.000000000e+00f},
    {9,14,6,8,2.000000000e+00f},
    {6,6,7,12,-1.000000000e+00f},
    {6,10,7,4,3.000000000e+00f},
    {14,6,6,9,-1.000000000e+00f},
    {14,9,6,3,3.000000000e+00f},
    {5,14,6,9,-1.000000000e+00f},
    {5,17,6,3,3.000000000e+00f},
    {10,8,6,9,-1.000000000e+00f},
    {12,8,2,9,3.000000000e+00f},
    {6,6,4,18,-1.000000000e+00f},
    {6,6,2,9,2.000000000e+00f},
    {8,15,2,9,2.000000000e+00f},
    {14,9,6,12,-1.000000000e+00f},
    {17,9,3,6,2.000000000e+00f},
    {14,15,3,6,2.000000000e+00f},
    {4,9,6,12,-1.000000000e+00f},
    {4,9,3,6,2.000000000e+00f},
    {7,15,3,6,2.000000000e+00f},
    {14,15,9,6,-1.000000000e+00f},
    {14,17,9,2,3.000000000e+00f},
    {0,20,18,4,-1.000000000e+00f},
    {0,20,9,2,2.000000000e+00f},
    {9,22,9,2,2.000000000e+00f},
    {13,18,9,6,-1.000000000e+00f},
    {13,20,9,2,3.000000000e+00f},
    {2,18,9,6,-1.000000000e+00f},
    {2,20,9,2,3.000000000e+00f},
    {6,16,18,3,-1.000000000e+00f},
    {6,17,18,1,3.000000000e+00f},
    {0,16,18,3,-1.000000000e+00f},
    {0,17,18,1,3.000000000e+00f},
    {19,2,4,22,-1.000000000e+00f},
    {21,2,2,11,2.000000000e+00f},
    {19,13,2,11,2.000000000e+00f},
    {1,2,4,22,-1.000000000e+00f},
    {1,2,2,11,2.000000000e+00f},
    {3,13,2,11,2.000000000e+00f},
    {15,0,2,24,-1.000000000e+00f},
    {15,0,1,24,2.000000000e+00f},
    {3,20,16,4,-1.000000000e+00f},
    {11,20,8,4,2.000000000e+00f},
    {11,6,4,18,-1.000000000e+00f},
    {13,6,2,9,2.000000000e+00f},
    {11,15,2,9,2.000000000e+00f},
    {7,9,10,14,-1.000000000e+00f},
    {7,9,5,7,2.000000000e+00f},
    {12,16,5,7,2.000000000e+00f},
    {14,6,6,9,-1.000000000e+00f},
    {14,9,6,3,3.000000000e+00f},
    {3,6,7,9,-1.000000000e+00f},
    {3,9,7,3,3.000000000e+00f},
    {20,4,4,20,-1.000000000e+00f},
    {22,4,2,10,2.000000000e+00f},
    {20,14,2,10,2.000000000e+00f},
    {7,6,6,9,-1.000000000e+00f},
    {7,9,6,3,3.000000000e+00f},
    {7,0,10,14,-1.000000000e+00f},
    {12,0,5,7,2.000000000e+00f},
    {7,7,5,7,2.000000000e+00f},
    {2,1,18,6,-1.000000000e+00f},
    {11,1,9,6,2.000000000e+00f},
    {15,0,2,24,-1.000000000e+00f},
    {15,0,1,24,2.000000000e+00f},
    {7,0,2,24,-1.000000000e+00f},
    {8,0,1,24,2.000000000e+00f},
    {13,12,6,7,-1.000000000e+00f},
    {13,12,3,7,2.000000000e+00f},
    {5,12,6,7,-1.000000000e+00f},
    {8,12,3,7,2.000000000e+00f},
    {3,5,18,19,-1.000000000e+00f},
    {9,5,6,19,3.000000000e+00f},
    {5,6,9,6,-1.000000000e+00f},
    {8,6,3,6,3.000000000e+00f},
    {9,5,9,6,-1.000000000e+00f},
    {12,5,3,6,3.000000000e+00f},
    {3,16,10,8,-1.000000000e+00f},
    {3,16,5,4,2.000000000e+00f},
    {8,20,5,4,2.000000000e+00f},
    {19,8,5,15,-1.000000000e+00f},
    {19,13,5,5,3.000000000e+00f},
    {0,8,5,15,-1.000000000e+00f},
    {0,13,5,5,3.000000000e+00f},
    {20,4,4,20,-1.000000000e+00f},
    {22,4,2,10,2.000000000e+00f},
    {20,14,2,10,2.000000000e+00f},
    {0,4,4,20,-1.000000000e+00f},
    {0,4,2,10,2.000000000e+00f},
    {2,14,2,10,2.000000000e+00f},
    {7,7,10,4,-1.000000000e+00f},
    {7,7,5,4,2.000000000e+00f},
    {4,19,14,4,-1.000000000e+00f},
    {11,19,7,4,2.000000000e+00f},
    {10,11,12,3,-1.000000000e+00f},
    {10,11,6,3,2.000000000e+00f},
    {0,1,24,3,-1.000000000e+00f},
    {0,2,24,1,3.000000000e+00f},
    {7,2,14,20,-1.000000000e+00f},
    {14,2,7,10,2.000000000e+00f},
    {7,12,7,10,2.000000000e+00f},
    {0,13,6,9,-1.000000000e+00f},
    {2,13,2,9,3.000000000e+00f},
    {13,0,4,19,-1.000000000e+00f},
    {13,0,2,19,2.000000000e+00f},
    {1,11,14,3,-1.000000000e+00f},
    {8,11,7,3,2.000000000e+00f},
    {7,1,16,20,-1.000000000e+00f},
    {15,1,8,10,2.000000000e+00f},
    {7,11,8,10,2.000000000e+00f},
    {0,10,21,9,-1.000000000e+00f},
    {7,10,7,9,3.000000000e+00f},
    {6,19,15,5,-1.000000000e+00f},
    {11,19,5,5,3.000000000e+00f},
    {8,10,6,6,-1.000000000e+00f},
    {11,10,3,6,2.000000000e+00f},
    {7,1,16,20,-1.000000000e+00f},
    {15,1,8,10,2.000000000e+00f},
    {7,11,8,10,2.000000000e+00f},
    {1,1,16,20,-1.000000000e+00f},
    {1,1,8,10,2.000000000e+00f},
    {9,11,8,10,2.000000000e+00f},
    {16,4,3,12,-1.000000000e+00f},
    {16,10,3,6,2.000000000e+00f},
    {5,4,3,12,-1.000000000e+00f},
    {5,10,3,6,2.000000000e+00f},
    {7,6,10,8,-1.000000000e+00f},
    {12,6,5,4,2.000000000e+00f},
    {7,10,5,4,2.000000000e+00f},
    {4,9,6,6,-1.000000000e+00f},
    {4,12,6,3,2.000000000e+00f},
    {6,5,12,4,-1.000000000e+00f},
    {6,7,12,2,2.000000000e+00f},
    {9,2,5,15,-1.000000000e+00f},
    {9,7,5,5,3.000000000e+00f},
    {15,0,9,6,-1.000000000e+00f},
    {15,2,9,2,3.000000000e+00f},
    {6,0,11,10,-1.000000000e+00f},
    {6,5,11,5,2.000000000e+00f},
    {12,7,4,12,-1.000000000e+00f},
    {12,13,4,6,2.000000000e+00f},
    {7,2,9,4,-1.000000000e+00f},
    {7,4,9,2,2.000000000e+00f},
    {6,0,13,6,-1.000000000e+00f},
    {6,2,13,2,3.000000000e+00f},
    {10,6,4,18,-1.000000000e+00f},
    {10,6,2,9,2.000000000e+00f},
    {12,15,2,9,2.000000000e+00f},
    {10,8,6,9,-1.000000000e+00f},
    {12,8,2,9,3.000000000e+00f},
    {3,18,10,6,-1.000000000e+00f},
    {3,20,10,2,3.000000000e+00f},
    {4,14,20,3,-1.000000000e+00f},
    {4,15,20,1,3.000000000e+00f},
    {2,15,9,6,-1.000000000e+00f},
    {2,17,9,2,3.000000000e+00f},
    {13,0,4,19,-1.000000000e+00f},
    {13,0,2,19,2.000000000e+00f},
    {7,0,4,19,-1.000000000e+00f},
    {9,0,2,19,2.000000000e+00f},
    {1,4,22,2,-1.000000000e+00f},
    {1,5,22,1,2.000000000e+00f},
    {0,0,9,6,-1.000000000e+00f},
    {0,2,9,2,3.000000000e+00f},
    {0,0,24,18,-1.000000000e+00f},
    {0,9,24,9,2.000000000e+00f},
    {3,2,16,8,-1.000000000e+00f},
    {3,6,16,4,2.000000000e+00f},
    {3,6,18,6,-1.000000000e+00f},
    {3,8,18,2,3.000000000e+00f},
    {3,1,6,10,-1.000000000e+00f},
    {5,1,2,10,3.000000000e+00f},
    {13,0,9,6,-1.000000000e+00f},
    {16,0,3,6,3.000000000e+00f},
    {2,0,9,6,-1.000000000e+00f},
    {5,0,3,6,3.000000000e+00f},
    {10,2,4,15,-1.000000000e+00f},
    {10,7,4,5,3.000000000e+00f},
    {6,0,7,10,-1.000000000e+00f},
    {6,5,7,5,2.000000000e+00f},
    {2,2,20,4,-1.000000000e+00f},
    {12,2,10,2,2.000000000e+00f},
    {2,4,10,2,2.000000000e+00f},
    {2,11,19,3,-1.000000000e+00f},
    {2,12,19,1,3.000000000e+00f},
    {10,8,6,9,-1.000000000e+00f},
    {12,8,2,9,3.000000000e+00f},
    {8,8,6,9,-1.000000000e+00f},
    {10,8,2,9,3.000000000e+00f},
    {13,8,4,9,-1.000000000e+00f},
    {13,8,2,9,2.000000000e+00f},
    {3,11,9,9,-1.000000000e+00f},
    {6,11,3,9,3.000000000e+00f},
    {3,9,18,5,-1.000000000e+00f},
    {9,9,6,5,3.000000000e+00f},
    {2,4,2,20,-1.000000000e+00f},
    {2,14,2,10,2.000000000e+00f},
    {14,17,8,6,-1.000000000e+00f},
    {14,20,8,3,2.000000000e+00f},
    {3,21,18,2,-1.000000000e+00f},
    {3,22,18,1,2.000000000e+00f},
    {5,4,15,6,-1.000000000e+00f},
    {10,4,5,6,3.000000000e+00f},
    {2,15,12,6,-1.000000000e+00f},
    {2,17,12,2,3.000000000e+00f},
    {17,8,6,9,-1.000000000e+00f},
    {17,11,6,3,3.000000000e+00f},
    {2,12,20,4,-1.000000000e+00f},
    {2,12,10,2,2.000000000e+00f},
    {12,14,10,2,2.000000000e+00f},
    {0,17,24,6,-1.000000000e+00f},
    {0,19,24,2,3.000000000e+00f},
    {7,16,9,4,-1.000000000e+00f},
    {7,18,9,2,2.000000000e+00f},
    {15,1,4,22,-1.000000000e+00f},
    {17,1,2,11,2.000000000e+00f},
    {15,12,2,11,2.000000000e+00f},
    {5,1,4,22,-1.000000000e+00f},
    {5,1,2,11,2.000000000e+00f},
    {7,12,2,11,2.000000000e+00f},
    {11,13,8,9,-1.000000000e+00f},
    {11,16,8,3,3.000000000e+00f},
    {6,1,6,9,-1.000000000e+00f},
    {8,1,2,9,3.000000000e+00f},
    {11,4,3,18,-1.000000000e+00f},
    {11,10,3,6,3.000000000e+00f},
    {5,8,12,6,-1.000000000e+00f},
    {5,8,6,3,2.000000000e+00f},
    {11,11,6,3,2.000000000e+00f},
    {15,7,5,8,-1.000000000e+00f},
    {15,11,5,4,2.000000000e+00f},
    {4,7,5,8,-1.000000000e+00f},
    {4,11,5,4,2.000000000e+00f},
    {12,6,6,12,-1.000000000e+00f},
    {15,6,3,6,2.000000000e+00f},
    {12,12,3,6,2.000000000e+00f},
    {6,6,6,12,-1.000000000e+00f},
    {6,6,3,6,2.000000000e+00f},
    {9,12,3,6,2.000000000e+00f},
    {5,9,14,8,-1.000000000e+00f},
    {12,9,7,4,2.000000000e+00f},
    {5,13,7,4,2.000000000e+00f},
    {9,1,3,14,-1.000000000e+00f},
    {9,8,3,7,2.000000000e+00f},
    {12,6,6,12,-1.000000000e+00f},
    {12,10,6,4,3.000000000e+00f},
    {4,5,4,18,-1.000000000e+00f},
    {4,5,2,9,2.000000000e+00f},
    {6,14,2,9,2.000000000e+00f},
    {4,6,16,18,-1.000000000e+00f},
    {4,12,16,6,3.000000000e+00f},
    {5,4,7,20,-1.000000000e+00f},
    {5,14,7,10,2.000000000e+00f},
    {14,8,8,12,-1.000000000e+00f},
    {14,14,8,6,2.000000000e+00f},
    {9,10,6,14,-1.000000000e+00f},
    {9,10,3,7,2.000000000e+00f},
    {12,17,3,7,2.000000000e+00f},
    {9,5,9,6,-1.000000000e+00f},
    {12,5,3,6,3.000000000e+00f},
    {9,4,3,18,-1.000000000e+00f},
    {10,4,1,18,3.000000000e+00f},
    {1,4,22,14,-1.000000000e+00f},
    {12,4,11,7,2.000000000e+00f},
    {1,11,11,7,2.000000000e+00f},
    {2,7,18,2,-1.000000000e+00f},
    {2,8,18,1,2.000000000e+00f},
    {12,6,6,12,-1.000000000e+00f},
    {12,10,6,4,3.000000000e+00f},
    {6,5,9,7,-1.000000000e+00f},
    {9,5,3,7,3.000000000e+00f},
    {12,7,4,12,-1.000000000e+00f},
    {12,13,4,6,2.000000000e+00f},
    {8,7,4,12,-1.000000000e+00f},
    {8,13,4,6,2.000000000e+00f},
    {7,2,10,22,-1.000000000e+00f},
    {7,13,10,11,2.000000000e+00f},
    {0,1,3,20,-1.000000000e+00f},
    {1,1,1,20,3.000000000e+00f},
    {4,13,18,4,-1.000000000e+00f},
    {13,13,9,2,2.000000000e+00f},
    {4,15,9,2,2.000000000e+00f},
    {2,13,18,4,-1.000000000e+00f},
    {2,13,9,2,2.000000000e+00f},
    {11,15,9,2,2.000000000e+00f},
    {15,15,9,6,-1.000000000e+00f},
    {15,17,9,2,3.000000000e+00f},
    {0,15,9,6,-1.000000000e+00f},
    {0,17,9,2,3.000000000e+00f},
    {6,0,18,24,-1.000000000e+00f},
    {15,0,9,12,2.000000000e+00f},
    {6,12,9,12,2.000000000e+00f},
    {6,6,6,12,-1.000000000e+00f},
    {6,10,6,4,3.000000000e+00f},
    {8,7,10,4,-1.000000000e+00f},
    {8,9,10,2,2.000000000e+00f},
    {1,9,18,6,-1.000000000e+00f},
    {1,9,9,3,2.000000000e+00f},
    {10,12,9,3,2.000000000e+00f},
    {6,6,18,3,-1.000000000e+00f},
    {6,7,18,1,3.000000000e+00f},
    {7,7,9,8,-1.000000000e+00f},
    {10,7,3,8,3.000000000e+00f},
    {10,12,6,12,-1.000000000e+00f},
    {12,12,2,12,3.000000000e+00f},
    {3,14,18,3,-1.000000000e+00f},
    {3,15,18,1,3.000000000e+00f},
    {15,17,9,7,-1.000000000e+00f},
    {18,17,3,7,3.000000000e+00f},
    {1,12,10,6,-1.000000000e+00f},
    {1,14,10,2,3.000000000e+00f},
    {15,17,9,7,-1.000000000e+00f},
    {18,17,3,7,3.000000000e+00f},
    {10,3,3,19,-1.000000000e+00f},
    {11,3,1,19,3.000000000e+00f},
    {15,17,9,7,-1.000000000e+00f},
    {18,17,3,7,3.000000000e+00f},
    {6,1,11,9,-1.000000000e+00f},
    {6,4,11,3,3.000000000e+00f},
    {15,17,9,7,-1.000000000e+00f},
    {18,17,3,7,3.000000000e+00f},
    {6,5,11,6,-1.000000000e+00f},
    {6,8,11,3,2.000000000e+00f},
    {16,7,8,5,-1.000000000e+00f},
    {16,7,4,5,2.000000000e+00f},
    {2,4,20,19,-1.000000000e+00f},
    {12,4,10,19,2.000000000e+00f},
    {2,1,21,6,-1.000000000e+00f},
    {9,1,7,6,3.000000000e+00f},
    {6,5,12,14,-1.000000000e+00f},
    {6,5,6,7,2.000000000e+00f},
    {12,12,6,7,2.000000000e+00f},
    {9,0,6,9,-1.000000000e+00f},
    {11,0,2,9,3.000000000e+00f},
    {2,11,8,5,-1.000000000e+00f},
    {6,11,4,5,2.000000000e+00f},
    {16,7,8,5,-1.000000000e+00f},
    {16,7,4,5,2.000000000e+00f},
    {0,7,8,5,-1.000000000e+00f},
    {4,7,4,5,2.000000000e+00f},
    {15,17,9,7,-1.000000000e+00f},
    {18,17,3,7,3.000000000e+00f},
    {8,6,8,10,-1.000000000e+00f},
    {8,6,4,5,2.000000000e+00f},
    {12,11,4,5,2.000000000e+00f},
    {15,15,9,9,-1.000000000e+00f},
    {18,15,3,9,3.000000000e+00f},
    {0,15,9,9,-1.000000000e+00f},
    {3,15,3,9,3.000000000e+00f},
    {12,10,9,7,-1.000000000e+00f},
    {15,10,3,7,3.000000000e+00f},
    {3,10,9,7,-1.000000000e+00f},
    {6,10,3,7,3.000000000e+00f},
    {13,15,10,8,-1.000000000e+00f},
    {18,15,5,4,2.000000000e+00f},
    {13,19,5,4,2.000000000e+00f},
    {0,1,6,12,-1.000000000e+00f},
    {0,1,3,6,2.000000000e+00f},
    {3,7,3,6,2.000000000e+00f},
    {10,0,6,12,-1.000000000e+00f},
    {13,0,3,6,2.000000000e+00f},
    {10,6,3,6,2.000000000e+00f},
    {7,0,10,12,-1.000000000e+00f},
    {7,0,5,6,2.000000000e+00f},
    {12,6,5,6,2.000000000e+00f},
    {4,1,16,8,-1.000000000e+00f},
    {4,1,8,8,2.000000000e+00f},
    {0,21,19,3,-1.000000000e+00f},
    {0,22,19,1,3.000000000e+00f},
    {6,9,18,4,-1.000000000e+00f},
    {15,9,9,2,2.000000000e+00f},
    {6,11,9,2,2.000000000e+00f},
    {3,4,9,6,-1.000000000e+00f},
    {3,6,9,2,3.000000000e+00f},
    {9,1,6,15,-1.000000000e+00f},
    {9,6,6,5,3.000000000e+00f},
    {5,9,6,6,-1.000000000e+00f},
    {8,9,3,6,2.000000000e+00f},
    {5,1,14,9,-1.000000000e+00f},
    {5,4,14,3,3.000000000e+00f},
    {3,0,8,20,-1.000000000e+00f},
    {3,0,4,10,2.000000000e+00f},
    {7,10,4,10,2.000000000e+00f},
    {5,0,7,9,-1.000000000e+00f},
    {5,3,7,3,3.000000000e+00f},
    {6,6,12,5,-1.000000000e+00f},
    {10,6,4,5,3.000000000e+00f},
    {0,1,8,14,-1.000000000e+00f},
    {4,1,4,14,2.000000000e+00f},
    {2,12,22,4,-1.000000000e+00f},
    {2,14,22,2,2.000000000e+00f},
    {8,17,6,6,-1.000000000e+00f},
    {8,20,6,3,2.000000000e+00f},
    {18,1,6,7,-1.000000000e+00f},
    {18,1,3,7,2.000000000e+00f},
    {0,0,6,6,-1.000000000e+00f},
    {3,0,3,6,2.000000000e+00f},
    {4,6,17,18,-1.000000000e+00f},
    {4,12,17,6,3.000000000e+00f},
    {6,0,12,6,-1.000000000e+00f},
    {6,0,6,3,2.000000000e+00f},
    {12,3,6,3,2.000000000e+00f},
    {4,7,18,4,-1.000000000e+00f},
    {13,7,9,2,2.000000000e+00f},
    {4,9,9,2,2.000000000e+00f},
    {4,12,10,6,-1.000000000e+00f},
    {4,14,10,2,3.000000000e+00f},
    {7,9,10,12,-1.000000000e+00f},
    {12,9,5,6,2.000000000e+00f},
    {7,15,5,6,2.000000000e+00f},
    {0,1,24,3,-1.000000000e+00f},
    {8,1,8,3,3.000000000e+00f},
    {13,11,6,6,-1.000000000e+00f},
    {13,11,3,6,2.000000000e+00f},
    {5,11,6,6,-1.000000000e+00f},
    {8,11,3,6,2.000000000e+00f},
    {3,10,19,3,-1.000000000e+00f},
    {3,11,19,1,3.000000000e+00f},
    {0,2,6,9,-1.000000000e+00f},
    {0,5,6,3,3.000000000e+00f},
    {14,16,10,6,-1.000000000e+00f},
    {14,18,10,2,3.000000000e+00f},
    {0,16,10,6,-1.000000000e+00f},
    {0,18,10,2,3.000000000e+00f},
    {14,13,9,6,-1.000000000e+00f},
    {14,15,9,2,3.000000000e+00f},
    {0,16,18,3,-1.000000000e+00f},
    {0,17,18,1,3.000000000e+00f},
    {6,16,18,3,-1.000000000e+00f},
    {6,17,18,1,3.000000000e+00f},
    {0,18,9,6,-1.000000000e+00f},
    {0,20,9,2,3.000000000e+00f},
    {14,13,9,6,-1.000000000e+00f},
    {14,15,9,2,3.000000000e+00f},
    {6,2,6,9,-1.000000000e+00f},
    {8,2,2,9,3.000000000e+00f},
    {15,8,4,12,-1.000000000e+00f},
    {15,8,2,12,2.000000000e+00f},
    {8,13,8,8,-1.000000000e+00f},
    {8,17,8,4,2.000000000e+00f},
    {4,20,18,3,-1.000000000e+00f},
    {10,20,6,3,3.000000000e+00f},
    {5,8,4,12,-1.000000000e+00f},
    {7,8,2,12,2.000000000e+00f},
    {7,7,12,3,-1.000000000e+00f},
    {7,7,6,3,2.000000000e+00f},
    {10,6,4,9,-1.000000000e+00f},
    {12,6,2,9,2.000000000e+00f},
    {5,20,18,3,-1.000000000e+00f},
    {11,20,6,3,3.000000000e+00f},
    {1,20,18,3,-1.000000000e+00f},
    {7,20,6,3,3.000000000e+00f},
    {18,1,6,20,-1.000000000e+00f},
    {21,1,3,10,2.000000000e+00f},
    {18,11,3,10,2.000000000e+00f},
    {0,1,6,20,-1.000000000e+00f},
    {0,1,3,10,2.000000000e+00f},
    {3,11,3,10,2.000000000e+00f},
    {13,3,4,18,-1.000000000e+00f},
    {15,3,2,9,2.000000000e+00f},
    {13,12,2,9,2.000000000e+00f},
    {0,2,6,12,-1.000000000e+00f},
    {0,6,6,4,3.000000000e+00f},
    {12,9,12,6,-1.000000000e+00f},
    {18,9,6,3,2.000000000e+00f},
    {12,12,6,3,2.000000000e+00f},
    {7,3,4,18,-1.000000000e+00f},
    {7,3,2,9,2.000000000e+00f},
    {9,12,2,9,2.000000000e+00f},
    {14,0,6,9,-1.000000000e+00f},
    {16,0,2,9,3.000000000e+00f},
    {0,9,12,6,-1.000000000e+00f},
    {0,9,6,3,2.000000000e+00f},
    {6,12,6,3,2.000000000e+00f},
    {14,4,8,20,-1.000000000e+00f},
    {18,4,4,10,2.000000000e+00f},
    {14,14,4,10,2.000000000e+00f},
    {2,4,8,20,-1.000000000e+00f},
    {2,4,4,10,2.000000000e+00f},
    {6,14,4,10,2.000000000e+00f},
    {14,13,9,6,-1.000000000e+00f},
    {14,15,9,2,3.000000000e+00f},
    {1,13,9,6,-1.000000000e+00f},
    {1,15,9,2,3.000000000e+00f},
    {3,15,18,3,-1.000000000e+00f},
    {9,15,6,3,3.000000000e+00f},
    {5,13,9,6,-1.000000000e+00f},
    {5,15,9,2,3.000000000e+00f},
    {5,0,18,3,-1.000000000e+00f},
    {5,1,18,1,3.000000000e+00f},
    {8,2,6,7,-1.000000000e+00f},
    {11,2,3,7,2.000000000e+00f},
    {9,1,9,6,-1.000000000e+00f},
    {12,1,3,6,3.000000000e+00f},
    {6,1,9,6,-1.000000000e+00f},
    {9,1,3,6,3.000000000e+00f},
    {5,6,14,6,-1.000000000e+00f},
    {12,6,7,3,2.000000000e+00f},
    {5,9,7,3,2.000000000e+00f},
    {8,2,6,13,-1.000000000e+00f},
    {10,2,2,13,3.000000000e+00f},
    {6,11,12,6,-1.000000000e+00f},
    {12,11,6,3,2.000000000e+00f},
    {6,14,6,3,2.000000000e+00f},
    {3,1,18,15,-1.000000000e+00f},
    {9,1,6,15,3.000000000e+00f},
    {13,0,6,7,-1.000000000e+00f},
    {13,0,3,7,2.000000000e+00f},
    {3,3,16,6,-1.000000000e+00f},
    {3,6,16,3,2.000000000e+00f},
    {12,1,3,12,-1.000000000e+00f},
    {12,7,3,6,2.000000000e+00f},
    {7,7,6,9,-1.000000000e+00f},
    {9,7,2,9,3.000000000e+00f},
    {13,0,4,24,-1.000000000e+00f},
    {13,0,2,24,2.000000000e+00f},
    {7,0,4,24,-1.000000000e+00f},
    {9,0,2,24,2.000000000e+00f},
    {11,9,5,12,-1.000000000e+00f},
    {11,13,5,4,3.000000000e+00f},
    {7,15,9,6,-1.000000000e+00f},
    {7,17,9,2,3.000000000e+00f},
    {5,7,18,6,-1.000000000e+00f},
    {5,9,18,2,3.000000000e+00f},
    {8,9,5,12,-1.000000000e+00f},
    {8,13,5,4,3.000000000e+00f},
    {4,17,17,6,-1.000000000e+00f},
    {4,19,17,2,3.000000000e+00f},
    {0,3,18,14,-1.000000000e+00f},
    {0,3,9,7,2.000000000e+00f},
    {9,10,9,7,2.000000000e+00f},
    {0,1,24,2,-1.000000000e+00f},
    {0,2,24,1,2.000000000e+00f},
    {0,15,18,3,-1.000000000e+00f},
    {0,16,18,1,3.000000000e+00f},
    {9,0,6,9,-1.000000000e+00f},
    {11,0,2,9,3.000000000e+00f},
    {3,3,14,12,-1.000000000e+00f},
    {3,9,14,6,2.000000000e+00f},
    {12,1,3,12,-1.000000000e+00f},
    {12,7,3,6,2.000000000e+00f},
    {8,0,6,9,-1.000000000e+00f},
    {10,0,2,9,3.000000000e+00f},
    {10,6,6,10,-1.000000000e+00f},
    {12,6,2,10,3.000000000e+00f},
    {5,0,6,9,-1.000000000e+00f},
    {7,0,2,9,3.000000000e+00f},
    {2,0,21,7,-1.000000000e+00f},
    {9,0,7,7,3.000000000e+00f},
    {6,11,12,5,-1.000000000e+00f},
    {10,11,4,5,3.000000000e+00f},
    {8,7,9,8,-1.000000000e+00f},
    {11,7,3,8,3.000000000e+00f},
    {9,6,6,18,-1.000000000e+00f},
    {9,6,3,9,2.000000000e+00f},
    {12,15,3,9,2.000000000e+00f},
    {15,14,8,10,-1.000000000e+00f},
    {19,14,4,5,2.000000000e+00f},
    {15,19,4,5,2.000000000e+00f},
    {1,14,8,10,-1.000000000e+00f},
    {1,14,4,5,2.000000000e+00f},
    {5,19,4,5,2.000000000e+00f},
    {11,0,8,10,-1.000000000e+00f},
    {15,0,4,5,2.000000000e+00f},
    {11,5,4,5,2.000000000e+00f},
    {5,0,8,10,-1.000000000e+00f},
    {5,0,4,5,2.000000000e+00f},
    {9,5,4,5,2.000000000e+00f},
    {6,1,12,5,-1.000000000e+00f},
    {6,1,6,5,2.000000000e+00f},
    {1,12,18,2,-1.000000000e+00f},
    {10,12,9,2,2.000000000e+00f},
    {2,8,20,6,-1.000000000e+00f},
    {12,8,10,3,2.000000000e+00f},
    {2,11,10,3,2.000000000e+00f},
    {7,6,9,7,-1.000000000e+00f},
    {10,6,3,7,3.000000000e+00f},
    {10,5,8,16,-1.000000000e+00f},
    {14,5,4,8,2.000000000e+00f},
    {10,13,4,8,2.000000000e+00f},
    {3,9,16,8,-1.000000000e+00f},
    {3,9,8,4,2.000000000e+00f},
    {11,13,8,4,2.000000000e+00f},
    {7,8,10,4,-1.000000000e+00f},
    {7,8,5,4,2.000000000e+00f},
    {7,12,10,8,-1.000000000e+00f},
    {7,12,5,4,2.000000000e+00f},
    {12,16,5,4,2.000000000e+00f},
    {9,19,15,4,-1.000000000e+00f},
    {14,19,5,4,3.000000000e+00f},
    {1,0,18,9,-1.000000000e+00f},
    {7,0,6,9,3.000000000e+00f},
    {13,4,10,8,-1.000000000e+00f},
    {18,4,5,4,2.000000000e+00f},
    {13,8,5,4,2.000000000e+00f},
    {3,16,18,4,-1.000000000e+00f},
    {9,16,6,4,3.000000000e+00f},
    {8,7,10,12,-1.000000000e+00f},
    {13,7,5,6,2.000000000e+00f},
    {8,13,5,6,2.000000000e+00f},
    {6,7,10,12,-1.000000000e+00f},
    {6,7,5,6,2.000000000e+00f},
    {11,13,5,6,2.000000000e+00f},
    {4,6,18,7,-1.000000000e+00f},
    {10,6,6,7,3.000000000e+00f},
    {0,17,18,3,-1.000000000e+00f},
    {0,18,18,1,3.000000000e+00f},
    {3,17,18,3,-1.000000000e+00f},
    {3,18,18,1,3.000000000e+00f},
    {2,4,6,10,-1.000000000e+00f},
    {4,4,2,10,3.000000000e+00f},
    {16,0,8,24,-1.000000000e+00f},
    {16,0,4,24,2.000000000e+00f},
    {4,0,8,15,-1.000000000e+00f},
    {8,0,4,15,2.000000000e+00f},
    {16,0,8,24,-1.000000000e+00f},
    {16,0,4,24,2.000000000e+00f},
    {1,4,18,9,-1.000000000e+00f},
    {7,4,6,9,3.000000000e+00f},
    {15,12,9,6,-1.000000000e+00f},
    {15,14,9,2,3.000000000e+00f},
    {3,9,18,6,-1.000000000e+00f},
    {3,9,9,3,2.000000000e+00f},
    {12,12,9,3,2.000000000e+00f},
    {18,5,6,9,-1.000000000e+00f},
    {18,8,6,3,3.000000000e+00f},
    {0,5,6,9,-1.000000000e+00f},
    {0,8,6,3,3.000000000e+00f},
    {4,7,18,4,-1.000000000e+00f},
    {13,7,9,2,2.000000000e+00f},
    {4,9,9,2,2.000000000e+00f},
    {2,1,12,20,-1.000000000e+00f},
    {2,1,6,10,2.000000000e+00f},
    {8,11,6,10,2.000000000e+00f},
    {17,0,6,23,-1.000000000e+00f},
    {17,0,3,23,2.000000000e+00f},
    {1,6,2,18,-1.000000000e+00f},
    {1,15,2,9,2.000000000e+00f},
    {8,8,10,6,-1.000000000e+00f},
    {8,10,10,2,3.000000000e+00f},
    {0,6,20,6,-1.000000000e+00f},
    {0,6,10,3,2.000000000e+00f},
    {10,9,10,3,2.000000000e+00f},
    {11,12,12,5,-1.000000000e+00f},
    {15,12,4,5,3.000000000e+00f},
    {0,4,3,19,-1.000000000e+00f},
    {1,4,1,19,3.000000000e+00f},
    {19,1,3,18,-1.000000000e+00f},
    {20,1,1,18,3.000000000e+00f},
    {2,1,3,18,-1.000000000e+00f},
    {3,1,1,18,3.000000000e+00f},
    {3,10,18,3,-1.000000000e+00f},
    {9,10,6,3,3.000000000e+00f},
    {4,4,10,9,-1.000000000e+00f},
    {9,4,5,9,2.000000000e+00f},
    {7,13,14,7,-1.000000000e+00f},
    {7,13,7,7,2.000000000e+00f},
    {3,13,14,7,-1.000000000e+00f},
    {10,13,7,7,2.000000000e+00f},
    {8,15,9,6,-1.000000000e+00f},
    {11,15,3,6,3.000000000e+00f},
    {4,14,8,10,-1.000000000e+00f},
    {4,14,4,5,2.000000000e+00f},
    {8,19,4,5,2.000000000e+00f},
    {10,14,4,10,-1.000000000e+00f},
    {10,19,4,5,2.000000000e+00f},
    {3,8,5,16,-1.000000000e+00f},
    {3,16,5,8,2.000000000e+00f},
    {15,10,9,6,-1.000000000e+00f},
    {15,12,9,2,3.000000000e+00f},
    {0,10,9,6,-1.000000000e+00f},
    {0,12,9,2,3.000000000e+00f},
    {6,7,12,9,-1.000000000e+00f},
    {6,10,12,3,3.000000000e+00f},
    {9,10,5,8,-1.000000000e+00f},
    {9,14,5,4,2.000000000e+00f},
    {12,1,3,12,-1.000000000e+00f},
    {12,7,3,6,2.000000000e+00f},
    {8,15,6,9,-1.000000000e+00f},
    {10,15,2,9,3.000000000e+00f},
    {16,6,7,6,-1.000000000e+00f},
    {16,9,7,3,2.000000000e+00f},
    {8,1,4,22,-1.000000000e+00f},
    {10,1,2,22,2.000000000e+00f},
    {6,6,14,3,-1.000000000e+00f},
    {6,6,7,3,2.000000000e+00f},
    {0,18,19,3,-1.000000000e+00f},
    {0,19,19,1,3.000000000e+00f},
    {17,0,6,24,-1.000000000e+00f},
    {17,0,3,24,2.000000000e+00f},
    {0,13,15,6,-1.000000000e+00f},
    {5,13,5,6,3.000000000e+00f},
    {9,6,10,14,-1.000000000e+00f},
    {14,6,5,7,2.000000000e+00f},
    {9,13,5,7,2.000000000e+00f},
    {1,6,8,10,-1.000000000e+00f},
    {1,6,4,5,2.000000000e+00f},
    {5,11,4,5,2.000000000e+00f},
    {7,6,12,5,-1.000000000e+00f},
    {7,6,6,5,2.000000000e+00f},
    {7,7,9,6,-1.000000000e+00f},
    {10,7,3,6,3.000000000e+00f},
    {7,8,14,14,-1.000000000e+00f},
    {14,8,7,7,2.000000000e+00f},
    {7,15,7,7,2.000000000e+00f},
    {3,8,14,14,-1.000000000e+00f},
    {3,8,7,7,2.000000000e+00f},
    {10,15,7,7,2.000000000e+00f},
    {9,8,13,4,-1.000000000e+00f},
    {9,10,13,2,2.000000000e+00f},
    {3,2,6,12,-1.000000000e+00f},
    {3,2,3,6,2.000000000e+00f},
    {6,8,3,6,2.000000000e+00f},
    {6,10,17,6,-1.000000000e+00f},
    {6,13,17,3,2.000000000e+00f},
    {1,10,17,6,-1.000000000e+00f},
    {1,13,17,3,2.000000000e+00f},
    {16,7,8,9,-1.000000000e+00f},
    {16,10,8,3,3.000000000e+00f},
    {0,7,8,9,-1.000000000e+00f},
    {0,10,8,3,3.000000000e+00f},
    {0,9,24,10,-1.000000000e+00f},
    {12,9,12,5,2.000000000e+00f},
    {0,14,12,5,2.000000000e+00f},
    {3,2,15,8,-1.000000000e+00f},
    {8,2,5,8,3.000000000e+00f},
    {4,2,18,8,-1.000000000e+00f},
    {10,2,6,8,3.000000000e+00f},
    {0,1,18,4,-1.000000000e+00f},
    {0,1,9,2,2.000000000e+00f},
    {9,3,9,2,2.000000000e+00f},
    {20,2,3,18,-1.000000000e+00f},
    {21,2,1,18,3.000000000e+00f},
    {1,3,3,19,-1.000000000e+00f},
    {2,3,1,19,3.000000000e+00f},
    {18,8,6,16,-1.000000000e+00f},
    {20,8,2,16,3.000000000e+00f},
    {0,8,6,16,-1.000000000e+00f},
    {2,8,2,16,3.000000000e+00f},
    {8,18,11,6,-1.000000000e+00f},
    {8,20,11,2,3.000000000e+00f},
    {4,6,12,5,-1.000000000e+00f},
    {8,6,4,5,3.000000000e+00f},
    {7,6,12,5,-1.000000000e+00f},
    {11,6,4,5,3.000000000e+00f},
    {6,3,9,6,-1.000000000e+00f},
    {9,3,3,6,3.000000000e+00f},
    {7,6,12,5,-1.000000000e+00f},
    {7,6,6,5,2.000000000e+00f},
    {9,8,6,7,-1.000000000e+00f},
    {12,8,3,7,2.000000000e+00f},
    {8,2,9,6,-1.000000000e+00f},
    {11,2,3,6,3.000000000e+00f},
    {8,14,6,9,-1.000000000e+00f},
    {8,17,6,3,3.000000000e+00f},
    {8,2,9,6,-1.000000000e+00f},
    {11,2,3,6,3.000000000e+00f},
    {4,3,16,20,-1.000000000e+00f},
    {4,3,8,10,2.000000000e+00f},
    {12,13,8,10,2.000000000e+00f},
    {7,6,10,12,-1.000000000e+00f},
    {12,6,5,6,2.000000000e+00f},
    {7,12,5,6,2.000000000e+00f},
    {0,2,7,12,-1.000000000e+00f},
    {0,6,7,4,3.000000000e+00f},
    {12,17,11,6,-1.000000000e+00f},
    {12,19,11,2,3.000000000e+00f},
    {4,7,12,8,-1.000000000e+00f},
    {4,7,6,4,2.000000000e+00f},
    {10,11,6,4,2.000000000e+00f},
    {8,11,8,10,-1.000000000e+00f},
    {12,11,4,5,2.000000000e+00f},
    {8,16,4,5,2.000000000e+00f},
    {9,1,4,9,-1.000000000e+00f},
    {11,1,2,9,2.000000000e+00f},
    {14,0,3,22,-1.000000000e+00f},
    {15,0,1,22,3.000000000e+00f},
    {7,0,3,22,-1.000000000e+00f},
    {8,0,1,22,3.000000000e+00f},
    {4,7,18,4,-1.000000000e+00f},
    {13,7,9,2,2.000000000e+00f},
    {4,9,9,2,2.000000000e+00f},
    {10,2,4,15,-1.000000000e+00f},
    {10,7,4,5,3.000000000e+00f},
    {12,1,3,12,-1.000000000e+00f},
    {12,7,3,6,2.000000000e+00f},
    {0,0,18,13,-1.000000000e+00f},
    {9,0,9,13,2.000000000e+00f},
    {16,0,3,24,-1.000000000e+00f},
    {17,0,1,24,3.000000000e+00f},
    {5,0,3,24,-1.000000000e+00f},
    {6,0,1,24,3.000000000e+00f},
    {10,15,5,8,-1.000000000e+00f},
    {10,19,5,4,2.000000000e+00f},
    {2,18,18,2,-1.000000000e+00f},
    {2,19,18,1,2.000000000e+00f},
    {2,8,20,3,-1.000000000e+00f},
    {2,9,20,1,3.000000000e+00f},
    {7,6,9,6,-1.000000000e+00f},
    {7,8,9,2,3.000000000e+00f},
    {3,2,19,10,-1.000000000e+00f},
    {3,7,19,5,2.000000000e+00f},
    {2,7,19,3,-1.000000000e+00f},
    {2,8,19,1,3.000000000e+00f},
    {15,6,9,4,-1.000000000e+00f},
    {15,8,9,2,2.000000000e+00f},
    {2,2,18,8,-1.000000000e+00f},
    {8,2,6,8,3.000000000e+00f},
    {10,9,14,4,-1.000000000e+00f},
    {10,9,7,4,2.000000000e+00f},
    {4,4,6,16,-1.000000000e+00f},
    {7,4,3,16,2.000000000e+00f},
    {15,8,9,16,-1.000000000e+00f},
    {18,8,3,16,3.000000000e+00f},
    {0,8,9,16,-1.000000000e+00f},
    {3,8,3,16,3.000000000e+00f},
    {18,0,6,14,-1.000000000e+00f},
    {20,0,2,14,3.000000000e+00f},
    {0,0,6,14,-1.000000000e+00f},
    {2,0,2,14,3.000000000e+00f},
    {15,0,6,22,-1.000000000e+00f},
    {17,0,2,22,3.000000000e+00f},
    {3,0,6,22,-1.000000000e+00f},
    {5,0,2,22,3.000000000e+00f},
    {12,2,12,20,-1.000000000e+00f},
    {16,2,4,20,3.000000000e+00f},
    {0,2,12,20,-1.000000000e+00f},
    {4,2,4,20,3.000000000e+00f},
    {11,6,4,9,-1.000000000e+00f},
    {11,6,2,9,2.000000000e+00f},
    {9,0,6,16,-1.000000000e+00f},
    {12,0,3,16,2.000000000e+00f},
    {12,1,3,12,-1.000000000e+00f},
    {12,7,3,6,2.000000000e+00f},
    {3,4,18,6,-1.000000000e+00f},
    {3,4,9,3,2.000000000e+00f},
    {12,7,9,3,2.000000000e+00f},
    {5,5,16,8,-1.000000000e+00f},
    {13,5,8,4,2.000000000e+00f},
    {5,9,8,4,2.000000000e+00f},
    {0,13,10,6,-1.000000000e+00f},
    {0,15,10,2,3.000000000e+00f},
    {8,14,9,6,-1.000000000e+00f},
    {8,16,9,2,3.000000000e+00f},
    {6,2,9,6,-1.000000000e+00f},
    {9,2,3,6,3.000000000e+00f},
    {14,1,10,8,-1.000000000e+00f},
    {19,1,5,4,2.000000000e+00f},
    {14,5,5,4,2.000000000e+00f},
    {9,1,3,12,-1.000000000e+00f},
    {9,7,3,6,2.000000000e+00f},
    {6,4,12,9,-1.000000000e+00f},
    {6,7,12,3,3.000000000e+00f},
    {6,5,12,6,-1.000000000e+00f},
    {10,5,4,6,3.000000000e+00f},
    {1,1,8,5,-1.000000000e+00f},
    {5,1,4,5,2.000000000e+00f},
    {12,12,6,8,-1.000000000e+00f},
    {12,16,6,4,2.000000000e+00f},
    {3,12,12,6,-1.000000000e+00f},
    {3,14,12,2,3.000000000e+00f},
    {9,18,12,6,-1.000000000e+00f},
    {15,18,6,3,2.000000000e+00f},
    {9,21,6,3,2.000000000e+00f},
    {4,13,6,6,-1.000000000e+00f},
    {4,16,6,3,2.000000000e+00f},
    {11,3,7,18,-1.000000000e+00f},
    {11,12,7,9,2.000000000e+00f},
    {3,9,18,3,-1.000000000e+00f},
    {9,9,6,3,3.000000000e+00f},
    {5,3,19,2,-1.000000000e+00f},
    {5,4,19,1,2.000000000e+00f},
    {4,2,12,6,-1.000000000e+00f},
    {4,2,6,3,2.000000000e+00f},
    {10,5,6,3,2.000000000e+00f},
    {9,6,6,9,-1.000000000e+00f},
    {11,6,2,9,3.000000000e+00f},
    {8,6,6,9,-1.000000000e+00f},
    {10,6,2,9,3.000000000e+00f},
    {16,9,5,15,-1.000000000e+00f},
    {16,14,5,5,3.000000000e+00f},
    {3,9,5,15,-1.000000000e+00f},
    {3,14,5,5,3.000000000e+00f},
    {6,6,14,6,-1.000000000e+00f},
    {13,6,7,3,2.000000000e+00f},
    {6,9,7,3,2.000000000e+00f},
    {8,6,3,14,-1.000000000e+00f},
    {8,13,3,7,2.000000000e+00f},
    {0,16,24,5,-1.000000000e+00f},
    {8,16,8,5,3.000000000e+00f},
    {0,20,20,3,-1.000000000e+00f},
    {10,20,10,3,2.000000000e+00f},
    {5,10,18,2,-1.000000000e+00f},
    {5,11,18,1,2.000000000e+00f},
    {0,6,6,10,-1.000000000e+00f},
    {2,6,2,10,3.000000000e+00f},
    {2,1,20,3,-1.000000000e+00f},
    {2,2,20,1,3.000000000e+00f},
    {9,13,6,11,-1.000000000e+00f},
    {11,13,2,11,3.000000000e+00f},
    {9,15,6,8,-1.000000000e+00f},
    {9,19,6,4,2.000000000e+00f},
    {9,12,6,9,-1.000000000e+00f},
    {9,15,6,3,3.000000000e+00f},
    {5,11,18,2,-1.000000000e+00f},
    {5,12,18,1,2.000000000e+00f},
    {2,6,15,6,-1.000000000e+00f},
    {2,8,15,2,3.000000000e+00f},
    {6,0,18,3,-1.000000000e+00f},
    {6,1,18,1,3.000000000e+00f},
    {5,0,3,18,-1.000000000e+00f},
    {6,0,1,18,3.000000000e+00f},
    {18,3,6,10,-1.000000000e+00f},
    {20,3,2,10,3.000000000e+00f},
    {0,3,6,10,-1.000000000e+00f},
    {2,3,2,10,3.000000000e+00f},
    {10,5,8,9,-1.000000000e+00f},
    {10,5,4,9,2.000000000e+00f},
    {6,5,8,9,-1.000000000e+00f},
    {10,5,4,9,2.000000000e+00f},
    {3,2,20,3,-1.000000000e+00f},
    {3,3,20,1,3.000000000e+00f},
    {5,2,13,4,-1.000000000e+00f},
    {5,4,13,2,2.000000000e+00f},
    {17,0,7,14,-1.000000000e+00f},
    {17,7,7,7,2.000000000e+00f},
    {0,0,7,14,-1.000000000e+00f},
    {0,7,7,7,2.000000000e+00f},
    {9,11,10,6,-1.000000000e+00f},
    {9,11,5,6,2.000000000e+00f},
    {5,11,10,6,-1.000000000e+00f},
    {10,11,5,6,2.000000000e+00f},
    {11,6,3,18,-1.000000000e+00f},
    {11,12,3,6,3.000000000e+00f},
    {0,16,18,3,-1.000000000e+00f},
    {0,17,18,1,3.000000000e+00f},
    {6,16,18,3,-1.000000000e+00f},
    {6,17,18,1,3.000000000e+00f},
    {4,6,9,10,-1.000000000e+00f},
    {4,11,9,5,2.000000000e+00f},
    {9,7,15,4,-1.000000000e+00f},
    {9,9,15,2,2.000000000e+00f},
    {5,6,12,6,-1.000000000e+00f},
    {5,6,6,3,2.000000000e+00f},
    {11,9,6,3,2.000000000e+00f},
    {6,1,12,9,-1.000000000e+00f},
    {6,4,12,3,3.000000000e+00f},
    {7,9,6,12,-1.000000000e+00f},
    {7,9,3,6,2.000000000e+00f},
    {10,15,3,6,2.000000000e+00f},
    {11,5,13,6,-1.000000000e+00f},
    {11,7,13,2,3.000000000e+00f},
    {1,11,22,13,-1.000000000e+00f},
    {12,11,11,13,2.000000000e+00f},
    {18,8,6,6,-1.000000000e+00f},
    {18,11,6,3,2.000000000e+00f},
    {0,8,6,6,-1.000000000e+00f},
    {0,11,6,3,2.000000000e+00f},
    {0,6,24,3,-1.000000000e+00f},
    {0,7,24,1,3.000000000e+00f},
    {0,5,10,6,-1.000000000e+00f},
    {0,7,10,2,3.000000000e+00f},
    {6,7,18,3,-1.000000000e+00f},
    {6,8,18,1,3.000000000e+00f},
    {0,0,10,6,-1.000000000e+00f},
    {0,2,10,2,3.000000000e+00f},
    {19,0,3,19,-1.000000000e+00f},
    {20,0,1,19,3.000000000e+00f},
    {4,6,12,16,-1.000000000e+00f},
    {4,6,6,8,2.000000000e+00f},
    {10,14,6,8,2.000000000e+00f},
    {19,6,4,18,-1.000000000e+00f},
    {21,6,2,9,2.000000000e+00f},
    {19,15,2,9,2.000000000e+00f},
    {1,6,4,18,-1.000000000e+00f},
    {1,6,2,9,2.000000000e+00f},
    {3,15,2,9,2.000000000e+00f},
    {3,21,18,3,-1.000000000e+00f},
    {3,22,18,1,3.000000000e+00f},
    {0,19,9,4,-1.000000000e+00f},
    {0,21,9,2,2.000000000e+00f},
    {12,18,12,6,-1.000000000e+00f},
    {18,18,6,3,2.000000000e+00f},
    {12,21,6,3,2.000000000e+00f},
    {7,18,9,4,-1.000000000e+00f},
    {7,20,9,2,2.000000000e+00f},
    {12,16,10,8,-1.000000000e+00f},
    {17,16,5,4,2.000000000e+00f},
    {12,20,5,4,2.000000000e+00f},
    {2,16,10,8,-1.000000000e+00f},
    {2,16,5,4,2.000000000e+00f},
    {7,20,5,4,2.000000000e+00f},
    {14,0,10,12,-1.000000000e+00f},
    {19,0,5,6,2.000000000e+00f},
    {14,6,5,6,2.000000000e+00f},
    {0,0,10,12,-1.000000000e+00f},
    {0,0,5,6,2.000000000e+00f},
    {5,6,5,6,2.000000000e+00f},
    {15,14,9,6,-1.000000000e+00f},
    {15,16,9,2,3.000000000e+00f},
    {0,14,9,6,-1.000000000e+00f},
    {0,16,9,2,3.000000000e+00f},
    {14,14,10,6,-1.000000000e+00f},
    {14,16,10,2,3.000000000e+00f},
    {0,14,10,6,-1.000000000e+00f},
    {0,16,10,2,3.000000000e+00f},
    {5,18,18,2,-1.000000000e+00f},
    {5,19,18,1,2.000000000e+00f},
    {0,18,18,3,-1.000000000e+00f},
    {0,19,18,1,3.000000000e+00f},
    {3,5,18,12,-1.000000000e+00f},
    {12,5,9,6,2.000000000e+00f},
    {3,11,9,6,2.000000000e+00f},
    {5,3,7,9,-1.000000000e+00f},
    {5,6,7,3,3.000000000e+00f},
    {4,0,19,15,-1.000000000e+00f},
    {4,5,19,5,3.000000000e+00f},
    {3,0,16,4,-1.000000000e+00f},
    {3,2,16,2,2.000000000e+00f},
    {4,12,16,12,-1.000000000e+00f},
    {4,12,8,12,2.000000000e+00f},
    {4,3,12,15,-1.000000000e+00f},
    {10,3,6,15,2.000000000e+00f},
    {16,4,2,19,-1.000000000e+00f},
    {16,4,1,19,2.000000000e+00f},
    {6,4,2,19,-1.000000000e+00f},
    {7,4,1,19,2.000000000e+00f},
    {13,14,8,10,-1.000000000e+00f},
    {17,14,4,5,2.000000000e+00f},
    {13,19,4,5,2.000000000e+00f},
    {3,14,8,10,-1.000000000e+00f},
    {3,14,4,5,2.000000000e+00f},
    {7,19,4,5,2.000000000e+00f},
    {12,6,3,18,-1.000000000e+00f},
    {12,12,3,6,3.000000000e+00f},
    {5,11,12,6,-1.000000000e+00f},
    {5,11,6,3,2.000000000e+00f},
    {11,14,6,3,2.000000000e+00f},
    {10,5,8,10,-1.000000000e+00f},
    {14,5,4,5,2.000000000e+00f},
    {10,10,4,5,2.000000000e+00f},
    {6,4,12,10,-1.000000000e+00f},
    {6,4,6,5,2.000000000e+00f},
    {12,9,6,5,2.000000000e+00f},
    {6,8,18,10,-1.000000000e+00f},
    {15,8,9,5,2.000000000e+00f},
    {6,13,9,5,2.000000000e+00f},
    {0,8,18,10,-1.000000000e+00f},
    {0,8,9,5,2.000000000e+00f},
    {9,13,9,5,2.000000000e+00f},
    {12,6,3,18,-1.000000000e+00f},
    {12,12,3,6,3.000000000e+00f},
    {0,14,18,3,-1.000000000e+00f},
    {0,15,18,1,3.000000000e+00f},
    {12,6,3,18,-1.000000000e+00f},
    {12,12,3,6,3.000000000e+00f},
    {9,6,3,18,-1.000000000e+00f},
    {9,12,3,6,3.000000000e+00f},
    {6,14,18,3,-1.000000000e+00f},
    {6,15,18,1,3.000000000e+00f},
    {0,5,18,3,-1.000000000e+00f},
    {0,6,18,1,3.000000000e+00f},
    {2,5,22,3,-1.000000000e+00f},
    {2,6,22,1,3.000000000e+00f},
    {0,0,21,10,-1.000000000e+00f},
    {7,0,7,10,3.000000000e+00f},
    {6,3,18,17,-1.000000000e+00f},
    {12,3,6,17,3.000000000e+00f},
    {0,3,18,17,-1.000000000e+00f},
    {6,3,6,17,3.000000000e+00f},
    {0,12,24,11,-1.000000000e+00f},
    {8,12,8,11,3.000000000e+00f},
    {4,10,16,6,-1.000000000e+00f},
    {4,13,16,3,2.000000000e+00f},
    {12,8,6,8,-1.000000000e+00f},
    {12,12,6,4,2.000000000e+00f},
    {6,14,8,7,-1.000000000e+00f},
    {10,14,4,7,2.000000000e+00f},
    {15,10,6,14,-1.000000000e+00f},
    {18,10,3,7,2.000000000e+00f},
    {15,17,3,7,2.000000000e+00f},
    {3,10,6,14,-1.000000000e+00f},
    {3,10,3,7,2.000000000e+00f},
    {6,17,3,7,2.000000000e+00f},
    {6,12,18,2,-1.000000000e+00f},
    {6,13,18,1,2.000000000e+00f},
    {5,8,10,6,-1.000000000e+00f},
    {5,10,10,2,3.000000000e+00f},
    {12,11,9,4,-1.000000000e+00f},
    {12,13,9,2,2.000000000e+00f},
    {0,11,9,6,-1.000000000e+00f},
    {0,13,9,2,3.000000000e+00f},
    {11,2,3,18,-1.000000000e+00f},
    {12,2,1,18,3.000000000e+00f},
    {10,2,3,18,-1.000000000e+00f},
    {11,2,1,18,3.000000000e+00f},
    {9,12,6,10,-1.000000000e+00f},
    {11,12,2,10,3.000000000e+00f},
    {1,10,6,9,-1.000000000e+00f},
    {1,13,6,3,3.000000000e+00f},
    {6,9,16,6,-1.000000000e+00f},
    {14,9,8,3,2.000000000e+00f},
    {6,12,8,3,2.000000000e+00f},
    {1,8,9,6,-1.000000000e+00f},
    {1,10,9,2,3.000000000e+00f},
    {7,7,16,6,-1.000000000e+00f},
    {7,9,16,2,3.000000000e+00f},
    {0,0,18,3,-1.000000000e+00f},
    {0,1,18,1,3.000000000e+00f},
    {10,0,6,9,-1.000000000e+00f},
    {12,0,2,9,3.000000000e+00f},
    {9,5,6,6,-1.000000000e+00f},
    {12,5,3,6,2.000000000e+00f},
    {10,6,4,18,-1.000000000e+00f},
    {12,6,2,9,2.000000000e+00f},
    {10,15,2,9,2.000000000e+00f},
    {8,0,6,9,-1.000000000e+00f},
    {10,0,2,9,3.000000000e+00f},
    {9,1,6,9,-1.000000000e+00f},
    {9,4,6,3,3.000000000e+00f},
    {1,0,18,9,-1.000000000e+00f},
    {1,3,18,3,3.000000000e+00f},
    {0,3,24,3,-1.000000000e+00f},
    {0,4,24,1,3.000000000e+00f},
    {6,14,9,4,-1.000000000e+00f},
    {6,16,9,2,2.000000000e+00f},
    {8,9,8,10,-1.000000000e+00f},
    {12,9,4,5,2.000000000e+00f},
    {8,14,4,5,2.000000000e+00f},
    {5,2,13,9,-1.000000000e+00f},
    {5,5,13,3,3.000000000e+00f},
    {4,4,16,9,-1.000000000e+00f},
    {4,7,16,3,3.000000000e+00f},
    {4,4,14,9,-1.000000000e+00f},
    {4,7,14,3,3.000000000e+00f},
    {8,5,9,6,-1.000000000e+00f},
    {8,7,9,2,3.000000000e+00f},
    {1,7,16,6,-1.000000000e+00f},
    {1,9,16,2,3.000000000e+00f},
    {10,5,13,9,-1.000000000e+00f},
    {10,8,13,3,3.000000000e+00f},
    {1,5,13,9,-1.000000000e+00f},
    {1,8,13,3,3.000000000e+00f},
    {0,4,24,6,-1.000000000e+00f},
    {12,4,12,3,2.000000000e+00f},
    {0,7,12,3,2.000000000e+00f},
    {1,14,10,9,-1.000000000e+00f},
    {1,17,10,3,3.000000000e+00f},
    {5,17,18,3,-1.000000000e+00f},
    {5,18,18,1,3.000000000e+00f},
    {0,16,18,3,-1.000000000e+00f},
    {0,17,18,1,3.000000000e+00f},
    {9,17,9,6,-1.000000000e+00f},
    {9,19,9,2,3.000000000e+00f},
    {1,20,22,4,-1.000000000e+00f},
    {1,20,11,2,2.000000000e+00f},
    {12,22,11,2,2.000000000e+00f},
    {8,14,8,6,-1.000000000e+00f},
    {8,17,8,3,2.000000000e+00f},
    {8,6,8,15,-1.000000000e+00f},
    {8,11,8,5,3.000000000e+00f},
    {5,4,18,3,-1.000000000e+00f},
    {5,5,18,1,3.000000000e+00f},
    {9,3,5,10,-1.000000000e+00f},
    {9,8,5,5,2.000000000e+00f},
    {6,8,12,3,-1.000000000e+00f},
    {6,8,6,3,2.000000000e+00f},
    {2,6,18,6,-1.000000000e+00f},
    {2,6,9,3,2.000000000e+00f},
    {11,9,9,3,2.000000000e+00f},
    {10,6,4,18,-1.000000000e+00f},
    {12,6,2,9,2.000000000e+00f},
    {10,15,2,9,2.000000000e+00f},
    {7,5,6,6,-1.000000000e+00f},
    {10,5,3,6,2.000000000e+00f},
    {14,5,2,18,-1.000000000e+00f},
    {14,14,2,9,2.000000000e+00f},
    {8,5,2,18,-1.000000000e+00f},
    {8,14,2,9,2.000000000e+00f},
    {9,2,10,6,-1.000000000e+00f},
    {9,2,5,6,2.000000000e+00f},
    {3,1,18,12,-1.000000000e+00f},
    {12,1,9,12,2.000000000e+00f},
    {5,2,17,22,-1.000000000e+00f},
    {5,13,17,11,2.000000000e+00f},
    {4,0,12,6,-1.000000000e+00f},
    {4,2,12,2,3.000000000e+00f},
    {6,9,16,6,-1.000000000e+00f},
    {14,9,8,3,2.000000000e+00f},
    {6,12,8,3,2.000000000e+00f},
    {9,0,5,18,-1.000000000e+00f},
    {9,9,5,9,2.000000000e+00f},
    {12,0,6,9,-1.000000000e+00f},
    {14,0,2,9,3.000000000e+00f},
    {6,0,6,9,-1.000000000e+00f},
    {8,0,2,9,3.000000000e+00f},
    {9,1,6,12,-1.000000000e+00f},
    {11,1,2,12,3.000000000e+00f},
    {5,9,13,4,-1.000000000e+00f},
    {5,11,13,2,2.000000000e+00f},
    {5,8,19,3,-1.000000000e+00f},
    {5,9,19,1,3.000000000e+00f},
    {9,9,6,8,-1.000000000e+00f},
    {9,13,6,4,2.000000000e+00f},
    {11,9,4,15,-1.000000000e+00f},
    {11,14,4,5,3.000000000e+00f},
    {2,0,6,14,-1.000000000e+00f},
    {2,0,3,7,2.000000000e+00f},
    {5,7,3,7,2.000000000e+00f},
    {15,1,6,14,-1.000000000e+00f},
    {18,1,3,7,2.000000000e+00f},
    {15,8,3,7,2.000000000e+00f},
    {3,1,6,14,-1.000000000e+00f},
    {3,1,3,7,2.000000000e+00f},
    {6,8,3,7,2.000000000e+00f},
    {3,20,18,4,-1.000000000e+00f},
    {12,20,9,2,2.000000000e+00f},
    {3,22,9,2,2.000000000e+00f},
    {5,0,4,20,-1.000000000e+00f},
    {5,0,2,10,2.000000000e+00f},
    {7,10,2,10,2.000000000e+00f},
    {16,8,8,12,-1.000000000e+00f},
    {20,8,4,6,2.000000000e+00f},
    {16,14,4,6,2.000000000e+00f},
    {0,8,8,12,-1.000000000e+00f},
    {0,8,4,6,2.000000000e+00f},
    {4,14,4,6,2.000000000e+00f},
    {13,13,10,8,-1.000000000e+00f},
    {18,13,5,4,2.000000000e+00f},
    {13,17,5,4,2.000000000e+00f},
    {1,13,10,8,-1.000000000e+00f},
    {1,13,5,4,2.000000000e+00f},
    {6,17,5,4,2.000000000e+00f},
    {15,8,4,15,-1.000000000e+00f},
    {15,13,4,5,3.000000000e+00f},
    {5,8,4,15,-1.000000000e+00f},
    {5,13,4,5,3.000000000e+00f},
    {6,11,16,12,-1.000000000e+00f},
    {6,15,16,4,3.000000000e+00f},
    {2,11,16,12,-1.000000000e+00f},
    {2,15,16,4,3.000000000e+00f},
    {14,12,7,9,-1.000000000e+00f},
    {14,15,7,3,3.000000000e+00f},
    {10,1,3,21,-1.000000000e+00f},
    {10,8,3,7,3.000000000e+00f},
    {13,11,9,4,-1.000000000e+00f},
    {13,13,9,2,2.000000000e+00f},
    {3,10,17,9,-1.000000000e+00f},
    {3,13,17,3,3.000000000e+00f},
    {13,8,8,15,-1.000000000e+00f},
    {13,13,8,5,3.000000000e+00f},
    {3,8,8,15,-1.000000000e+00f},
    {3,13,8,5,3.000000000e+00f},
    {11,14,10,8,-1.000000000e+00f},
    {16,14,5,4,2.000000000e+00f},
    {11,18,5,4,2.000000000e+00f},
    {0,18,22,6,-1.000000000e+00f},
    {0,18,11,3,2.000000000e+00f},
    {11,21,11,3,2.000000000e+00f},
    {0,16,24,4,-1.000000000e+00f},
    {0,16,12,4,2.000000000e+00f},
    {6,20,12,3,-1.000000000e+00f},
    {12,20,6,3,2.000000000e+00f},
    {18,12,6,12,-1.000000000e+00f},
    {21,12,3,6,2.000000000e+00f},
    {18,18,3,6,2.000000000e+00f},
    {0,12,6,12,-1.000000000e+00f},
    {0,12,3,6,2.000000000e+00f},
    {3,18,3,6,2.000000000e+00f},
    {15,17,9,6,-1.000000000e+00f},
    {15,19,9,2,3.000000000e+00f},
    {1,6,22,10,-1.000000000e+00f},
    {1,6,11,5,2.000000000e+00f},
    {12,11,11,5,2.000000000e+00f},
    {15,17,9,6,-1.000000000e+00f},
    {15,19,9,2,3.000000000e+00f},
    {0,18,18,2,-1.000000000e+00f},
    {0,19,18,1,2.000000000e+00f},
    {3,15,19,3,-1.000000000e+00f},
    {3,16,19,1,3.000000000e+00f},
    {0,13,18,3,-1.000000000e+00f},
    {0,14,18,1,3.000000000e+00f},
    {15,17,9,6,-1.000000000e+00f},
    {15,19,9,2,3.000000000e+00f},
    {0,17,9,6,-1.000000000e+00f},
    {0,19,9,2,3.000000000e+00f},
    {12,17,9,6,-1.000000000e+00f},
    {12,19,9,2,3.000000000e+00f},
    {3,17,9,6,-1.000000000e+00f},
    {3,19,9,2,3.000000000e+00f},
    {16,2,3,20,-1.000000000e+00f},
    {17,2,1,20,3.000000000e+00f},
    {0,13,24,8,-1.000000000e+00f},
    {0,17,24,4,2.000000000e+00f},
    {9,1,6,22,-1.000000000e+00f},
    {12,1,3,11,2.000000000e+00f},
    {9,12,3,11,2.000000000e+00f},
};
static const haar_feature_t haar_features[] = {
    {0,2},
    {2,2},
    {4,2},
    {6,2},
    {8,2},
    {10,2},
    {12,2},
    {14,2},
    {16,2},
    {18,2},
    {20,2},
    {22,2},
    {24,2},
    {26,2},
    {28,2},
    {30,2},
    {32,2},
    {34,2},
    {36,2},
    {38,2},
    {40,2},
    {42,2},
    {44,2},
    {46,2},
    {48,2},
    {50,2},
    {52,2},
    {54,2},
    {56,2},
    {58,2},
    {60,2},
    {62,2},
    {64,2},
    {66,2},
    {68,2},
    {70,3},
    {73,2},
    {75,2},
    {77,2},
    {79,2},
    {81,2},
    {83,2},
    {85,2},
    {87,2},
    {89,2},
    {91,2},
    {93,2},
    {95,2},
    {97,3},
    {100,2},
    {102,2},
    {104,2},
    {106,2},
    {108,2},
    {110,2},
    {112,2},
    {114,3},
    {117,2},
    {119,2},
    {121,2},
    {123,2},
    {125,2},
    {127,3},
    {130,2},
    {132,2},
    {134,2},
    {136,2},
    {138,2},
    {140,2},
    {142,2},
    {144,3},
    {147,2},
    {149,2},
    {151,2},
    {153,2},
    {155,3},
    {158,3},
    {161,2},
    {163,2},
    {165,2},
    {167,2},
    {169,2},
    {171,2},
    {173,2},
    {175,2},
    {177,2},
    {179,2},
    {181,2},
    {183,2},
    {185,2},
    {187,2},
    {189,2},
    {191,2},
    {193,2},
    {195,2},
    {197,2},
    {199,2},
    {201,2},
    {203,2},
    {205,2},
    {207,2},
    {209,2},
    {211,2},
    {213,2},
    {215,2},
    {217,3},
    {220,2},
    {222,2},
    {224,2},
    {226,3},
    {229,3},
    {232,2},
    {234,2},
    {236,2},
    {238,2},
    {240,2},
    {242,2},
    {244,2},
    {246,3},
    {249,2},
    {251,3},
    {254,3},
    {257,3},
    {260,2},
    {262,2},
    {264,2},
    {266,2},
    {268,2},
    {270,2},
    {272,2},
    {274,2},
    {276,2},
    {278,2},
    {280,2},
    {282,2},
    {284,2},
    {286,2},
    {288,2},
    {290,2},
    {292,2},
    {294,2},
    {296,2},
    {298,2},
    {300,2},
    {302,2},
    {304,2},
    {306,2},
    {308,2},
    {310,2},
    {312,2},
    {314,2},
    {316,2},
    {318,3},
    {321,2},
    {323,2},
    {325,2},
    {327,2},
    {329,2},
    {331,2},
    {333,2},
    {335,3},
    {338,2},
    {340,2},
    {342,2},
    {344,3},
    {347,2},
    {349,2},
    {351,2},
    {353,2},
    {355,2},
    {357,2},
    {359,2},
    {361,2},
    {363,2},
    {365,2},
    {367,2},
    {369,3},
    {372,3},
    {375,2},
    {377,2},
    {379,2},
    {381,2},
    {383,2},
    {385,2},
    {387,2},
    {389,2},
    {391,2},
    {393,3},
    {396,2},
    {398,2},
    {400,2},
    {402,2},
    {404,2},
    {406,2},
    {408,2},
    {410,2},
    {412,2},
    {414,2},
    {416,2},
    {418,2},
    {420,2},
    {422,2},
    {424,3},
    {427,2},
    {429,2},
    {431,2},
    {433,3},
    {436,3},
    {439,2},
    {441,2},
    {443,2},
    {445,2},
    {447,2},
    {449,2},
    {451,2},
    {453,3},
    {456,2},
    {458,3},
    {461,2},
    {463,2},
    {465,2},
    {467,2},
    {469,2},
    {471,3},
    {474,3},
    {477,2},
    {479,2},
    {481,2},
    {483,2},
    {485,2},
    {487,3},
    {490,2},
    {492,2},
    {494,2},
    {496,3},
    {499,3},
    {502,2},
    {504,2},
    {506,2},
    {508,2},
    {510,2},
    {512,3},
    {515,3},
    {518,2},
    {520,2},
    {522,2},
    {524,2},
    {526,2},
    {528,3},
    {531,3},
    {534,2},
    {536,2},
    {538,2},
    {540,2},
    {542,2},
    {544,3},
    {547,2},
    {549,2},
    {551,2},
    {553,2},
    {555,2},
    {557,3},
    {560,2},
    {562,2},
    {564,2},
    {566,2},
    {568,2},
    {570,2},
    {572,2},
    {574,2},
    {576,2},
    {578,2},
    {580,2},
    {582,2},
    {584,2},
    {586,2},
    {588,2},
    {590,2},
    {592,2},
    {594,2},
    {596,2},
    {598,2},
    {600,2},
    {602,2},
    {604,2},
    {606,2},
    {608,2},
    {610,2},
    {612,3},
    {615,2},
    {617,2},
    {619,3},
    {622,2},
    {624,2},
    {626,2},
    {628,2},
    {630,2},
    {632,2},
    {634,2},
    {636,2},
    {638,2},
    {640,2},
    {642,2},
    {644,2},
    {646,2},
    {648,2},
    {650,2},
    {652,2},
    {654,2},
    {656,2},
    {658,2},
    {660,2},
    {662,2},
    {664,2},
    {666,2},
    {668,2},
    {670,2},
    {672,3},
    {675,3},
    {678,3},
    {681,2},
    {683,2},
    {685,2},
    {687,2},
    {689,2},
    {691,2},
    {693,2},
    {695,3},
    {698,2},
    {700,2},
    {702,2},
    {704,2},
    {706,2},
    {708,2},
    {710,2},
    {712,2},
    {714,3},
    {717,3},
    {720,2},
    {722,2},
    {724,2},
    {726,2},
    {728,2},
    {730,2},
    {732,2},
    {734,2},
    {736,2},
    {738,2},
    {740,2},
    {742,2},
    {744,2},
    {746,2},
    {748,2},
    {750,2},
    {752,2},
    {754,2},
    {756,2},
    {758,2},
    {760,2},
    {762,3},
    {765,3},
    {768,3},
    {771,3},
    {774,3},
    {777,2},
    {779,2},
    {781,3},
    {784,3},
    {787,2},
    {789,2},
    {791,2},
    {793,2},
    {795,2},
    {797,3},
    {800,3},
    {803,3},
    {806,2},
    {808,2},
    {810,2},
    {812,2},
    {814,2},
    {816,2},
    {818,2},
    {820,2},
    {822,2},
    {824,2},
    {826,2},
    {828,2},
    {830,2},
    {832,2},
    {834,2},
    {836,2},
    {838,2},
    {840,2},
    {842,2},
    {844,2},
    {846,2},
    {848,2},
    {850,2},
    {852,2},
    {854,2},
    {856,2},
    {858,2},
    {860,2},
    {862,2},
    {864,2},
    {866,2},
    {868,2},
    {870,2},
    {872,2},
    {874,2},
    {876,2},
    {878,3},
    {881,2},
    {883,2},
    {885,3},
    {888,3},
    {891,2},
    {893,2},
    {895,2},
    {897,2},
    {899,2},
    {901,2},
    {903,2},
    {905,2},
    {907,2},
    {909,2},
    {911,2},
    {913,2},
    {915,2},
    {917,2},
    {919,2},
    {921,2},
    {923,2},
    {925,2},
    {927,2},
    {929,2},
    {931,2},
    {933,2},
    {935,2},
    {937,2},
    {939,2},
    {941,2},
    {943,2},
    {945,3},
    {948,2},
    {950,2},
    {952,2},
    {954,2},
    {956,2},
    {958,2},
    {960,3},
    {963,2},
    {965,3},
    {968,3},
    {971,2},
    {973,2},
    {975,2},
    {977,2},
    {979,3},
    {982,3},
    {985,3},
    {988,2},
    {990,3},
    {993,3},
    {996,2},
    {998,2},
    {1000,2},
    {1002,2},
    {1004,2},
    {1006,2},
    {1008,2},
    {1010,2},
    {1012,3},
    {1015,2},
    {1017,2},
    {1019,2},
    {1021,2},
    {1023,3},
    {1026,2},
    {1028,2},
    {1030,3},
    {1033,2},
    {1035,2},
    {1037,2},
    {1039,2},
    {1041,2},
    {1043,2},
    {1045,2},
    {1047,2},
    {1049,3},
    {1052,2},
    {1054,2},
    {1056,2},
    {1058,2},
    {1060,2},
    {1062,2},
    {1064,2},
    {1066,2},
    {1068,2},
    {1070,2},
    {1072,2},
    {1074,2},
    {1076,2},
    {1078,2},
    {1080,2},
    {1082,2},
    {1084,2},
    {1086,2},
    {1088,2},
    {1090,2},
    {1092,2},
    {1094,2},
    {1096,2},
    {1098,2},
    {1100,2},
    {1102,2},
    {1104,2},
    {1106,2},
    {1108,2},
    {1110,3},
    {1113,3},
    {1116,2},
    {1118,2},
    {1120,2},
    {1122,3},
    {1125,2},
    {1127,2},
    {1129,2},
    {1131,3},
    {1134,2},
    {1136,2},
    {1138,2},
    {1140,2},
    {1142,2},
    {1144,2},
    {1146,2},
    {1148,2},
    {1150,2},
    {1152,2},
    {1154,2},
    {1156,2},
    {1158,3},
    {1161,2},
    {1163,2},
    {1165,2},
    {1167,3},
    {1170,2},
    {1172,3},
    {1175,3},
    {1178,2},
    {1180,2},
    {1182,2},
    {1184,2},
    {1186,3},
    {1189,2},
    {1191,2},
    {1193,2},
    {1195,2},
    {1197,3},
    {1200,2},
    {1202,2},
    {1204,2},
    {1206,2},
    {1208,2},
    {1210,2},
    {1212,2},
    {1214,2},
    {1216,2},
    {1218,2},
    {1220,2},
    {1222,2},
    {1224,2},
    {1226,2},
    {1228,2},
    {1230,2},
    {1232,2},
    {1234,2},
    {1236,2},
    {1238,2},
    {1240,2},
    {1242,2},
    {1244,2},
    {1246,2},
    {1248,2},
    {1250,2},
    {1252,2},
    {1254,3},
    {1257,3},
    {1260,2},
    {1262,2},
    {1264,3},
    {1267,3},
    {1270,2},
    {1272,3},
    {1275,3},
    {1278,2},
    {1280,2},
    {1282,2},
    {1284,2},
    {1286,2},
    {1288,2},
    {1290,2},
    {1292,2},
    {1294,2},
    {1296,2},
    {1298,2},
    {1300,2},
    {1302,2},
    {1304,2},
    {1306,2},
    {1308,2},
    {1310,2},
    {1312,2},
    {1314,2},
    {1316,2},
    {1318,2},
    {1320,2},
    {1322,2},
    {1324,2},
    {1326,2},
    {1328,2},
    {1330,2},
    {1332,2},
    {1334,3},
    {1337,3},
    {1340,2},
    {1342,2},
    {1344,2},
    {1346,2},
    {1348,2},
    {1350,2},
    {1352,2},
    {1354,2},
    {1356,2},
    {1358,2},
    {1360,2},
    {1362,2},
    {1364,2},
    {1366,2},
    {1368,2},
    {1370,2},
    {1372,2},
    {1374,2},
    {1376,2},
    {1378,2},
    {1380,2},
    {1382,2},
    {1384,2},
    {1386,2},
    {1388,2},
    {1390,2},
    {1392,2},
    {1394,2},
    {1396,2},
    {1398,3},
    {1401,2},
    {1403,2},
    {1405,2},
    {1407,3},
    {1410,2},
    {1412,2},
    {1414,2},
    {1416,2},
    {1418,2},
    {1420,3},
    {1423,3},
    {1426,2},
    {1428,2},
    {1430,2},
    {1432,2},
    {1434,2},
    {1436,2},
    {1438,2},
    {1440,2},
    {1442,3},
    {1445,2},
    {1447,2},
    {1449,3},
    {1452,3},
    {1455,3},
    {1458,2},
    {1460,2},
    {1462,3},
    {1465,2},
    {1467,2},
    {1469,3},
    {1472,2},
    {1474,2},
    {1476,2},
    {1478,2},
    {1480,3},
    {1483,2},
    {1485,2},
    {1487,3},
    {1490,2},
    {1492,2},
    {1494,2},
    {1496,2},
    {1498,3},
    {1501,3},
    {1504,2},
    {1506,2},
    {1508,2},
    {1510,3},
    {1513,3},
    {1516,3},
    {1519,2},
    {1521,2},
    {1523,2},
    {1525,2},
    {1527,2},
    {1529,2},
    {1531,2},
    {1533,2},
    {1535,2},
    {1537,2},
    {1539,2},
    {1541,2},
    {1543,2},
    {1545,2},
    {1547,2},
    {1549,3},
    {1552,2},
    {1554,2},
    {1556,2},
    {1558,3},
    {1561,2},
    {1563,2},
    {1565,2},
    {1567,2},
    {1569,2},
    {1571,2},
    {1573,2},
    {1575,2},
    {1577,2},
    {1579,2},
    {1581,2},
    {1583,2},
    {1585,2},
    {1587,2},
    {1589,2},
    {1591,2},
    {1593,2},
    {1595,2},
    {1597,2},
    {1599,2},
    {1601,2},
    {1603,2},
    {1605,2},
    {1607,2},
    {1609,3},
    {1612,3},
    {1615,2},
    {1617,2},
    {1619,2},
    {1621,3},
    {1624,3},
    {1627,3},
    {1630,2},
    {1632,2},
    {1634,3},
    {1637,2},
    {1639,2},
    {1641,2},
    {1643,2},
    {1645,2},
    {1647,2},
    {1649,2},
    {1651,2},
    {1653,3},
    {1656,2},
    {1658,2},
    {1660,2},
    {1662,2},
    {1664,3},
    {1667,2},
    {1669,2},
    {1671,3},
    {1674,2},
    {1676,2},
    {1678,2},
    {1680,2},
    {1682,2},
    {1684,3},
    {1687,2},
    {1689,3},
    {1692,2},
    {1694,2},
    {1696,2},
    {1698,2},
    {1700,2},
    {1702,2},
    {1704,2},
    {1706,2},
    {1708,2},
    {1710,2},
    {1712,2},
    {1714,2},
    {1716,2},
    {1718,3},
    {1721,2},
    {1723,2},
    {1725,2},
    {1727,2},
    {1729,2},
    {1731,2},
    {1733,3},
    {1736,2},
    {1738,2},
    {1740,2},
    {1742,2},
    {1744,2},
    {1746,2},
    {1748,2},
    {1750,2},
    {1752,2},
    {1754,2},
    {1756,2},
    {1758,3},
    {1761,2},
    {1763,2},
    {1765,2},
    {1767,2},
    {1769,2},
    {1771,2},
    {1773,2},
    {1775,2},
    {1777,2},
    {1779,2},
    {1781,2},
    {1783,2},
    {1785,2},
    {1787,3},
    {1790,2},
    {1792,2},
    {1794,2},
    {1796,2},
    {1798,2},
    {1800,2},
    {1802,2},
    {1804,2},
    {1806,2},
    {1808,2},
    {1810,2},
    {1812,2},
    {1814,2},
    {1816,2},
    {1818,2},
    {1820,2},
    {1822,2},
    {1824,3},
    {1827,2},
    {1829,2},
    {1831,2},
    {1833,3},
    {1836,2},
    {1838,2},
    {1840,2},
    {1842,3},
    {1845,2},
    {1847,3},
    {1850,3},
    {1853,2},
    {1855,2},
    {1857,3},
    {1860,3},
    {1863,2},
    {1865,3},
    {1868,2},
    {1870,2},
    {1872,2},
    {1874,2},
    {1876,2},
    {1878,2},
    {1880,2},
    {1882,3},
    {1885,2},
    {1887,2},
    {1889,2},
    {1891,2},
    {1893,2},
    {1895,2},
    {1897,2},
    {1899,2},
    {1901,2},
    {1903,2},
    {1905,2},
    {1907,2},
    {1909,2},
    {1911,2},
    {1913,2},
    {1915,2},
    {1917,2},
    {1919,2},
    {1921,2},
    {1923,2},
    {1925,2},
    {1927,2},
    {1929,2},
    {1931,2},
    {1933,2},
    {1935,2},
    {1937,2},
    {1939,2},
    {1941,2},
    {1943,2},
    {1945,2},
    {1947,2},
    {1949,2},
    {1951,2},
    {1953,3},
    {1956,3},
    {1959,2},
    {1961,2},
    {1963,2},
    {1965,2},
    {1967,2},
    {1969,2},
    {1971,2},
    {1973,3},
    {1976,2},
    {1978,2},
    {1980,2},
    {1982,2},
    {1984,2},
    {1986,2},
    {1988,2},
    {1990,2},
    {1992,2},
    {1994,2},
    {1996,2},
    {1998,2},
    {2000,2},
    {2002,2},
    {2004,2},
    {2006,2},
    {2008,2},
    {2010,2},
    {2012,2},
    {2014,2},
    {2016,2},
    {2018,2},
    {2020,2},
    {2022,2},
    {2024,2},
    {2026,3},
    {2029,3},
    {2032,2},
    {2034,3},
    {2037,3},
    {2040,3},
    {2043,2},
    {2045,3},
    {2048,2},
    {2050,3},
    {2053,2},
    {2055,3},
    {2058,2},
    {2060,3},
    {2063,2},
    {2065,2},
    {2067,3},
    {2070,2},
    {2072,2},
    {2074,3},
    {2077,3},
    {2080,2},
    {2082,3},
    {2085,2},
    {2087,2},
    {2089,2},
    {2091,2},
    {2093,2},
    {2095,2},
    {2097,2},
    {2099,2},
    {2101,3},
    {2104,3},
    {2107,2},
    {2109,3},
    {2112,3},
    {2115,2},
    {2117,2},
    {2119,2},
    {2121,2},
    {2123,2},
    {2125,2},
    {2127,2},
    {2129,2},
    {2131,3},
    {2134,3},
    {2137,2},
    {2139,2},
    {2141,2},
    {2143,2},
    {2145,2},
    {2147,2},
    {2149,2},
    {2151,2},
    {2153,2},
    {2155,2},
    {2157,2},
    {2159,2},
    {2161,2},
    {2163,2},
    {2165,2},
    {2167,2},
    {2169,2},
    {2171,3},
    {2174,2},
    {2176,2},
    {2178,3},
    {2181,3},
    {2184,2},
    {2186,2},
    {2188,3},
    {2191,3},
    {2194,3},
    {2197,2},
    {2199,2},
    {2201,3},
    {2204,2},
    {2206,2},
    {2208,2},
    {2210,2},
    {2212,2},
    {2214,2},
    {2216,2},
    {2218,2},
    {2220,2},
    {2222,2},
    {2224,2},
    {2226,2},
    {2228,2},
    {2230,2},
    {2232,2},
    {2234,2},
    {2236,2},
    {2238,2},
    {2240,2},
    {2242,2},
    {2244,2},
    {2246,2},
    {2248,3},
    {2251,2},
    {2253,3},
    {2256,3},
    {2259,2},
    {2261,2},
    {2263,2},
    {2265,2},
    {2267,2},
    {2269,2},
    {2271,2},
    {2273,2},
    {2275,2},
    {2277,3},
    {2280,3},
    {2283,2},
    {2285,2},
    {2287,2},
    {2289,2},
    {2291,2},
    {2293,2},
    {2295,2},
    {2297,2},
    {2299,2},
    {2301,2},
    {2303,2},
    {2305,2},
    {2307,2},
    {2309,2},
    {2311,2},
    {2313,3},
    {2316,2},
    {2318,2},
    {2320,2},
    {2322,2},
    {2324,2},
    {2326,3},
    {2329,3},
    {2332,2},
    {2334,3},
    {2337,2},
    {2339,2},
    {2341,2},
    {2343,3},
    {2346,2},
    {2348,2},
    {2350,2},
    {2352,2},
    {2354,2},
    {2356,2},
    {2358,3},
    {2361,3},
    {2364,3},
    {2367,2},
    {2369,3},
    {2372,2},
    {2374,3},
    {2377,2},
    {2379,2},
    {2381,2},
    {2383,2},
    {2385,2},
    {2387,2},
    {2389,2},
    {2391,2},
    {2393,2},
    {2395,2},
    {2397,2},
    {2399,2},
    {2401,2},
    {2403,2},
    {2405,2},
    {2407,2},
    {2409,2},
    {2411,2},
    {2413,2},
    {2415,2},
    {2417,2},
    {2419,2},
    {2421,2},
    {2423,2},
    {2425,2},
    {2427,2},
    {2429,2},
    {2431,2},
    {2433,2},
    {2435,2},
    {2437,2},
    {2439,2},
    {2441,2},
    {2443,2},
    {2445,2},
    {2447,2},
    {2449,3},
    {2452,3},
    {2455,3},
    {2458,2},
    {2460,3},
    {2463,2},
    {2465,2},
    {2467,2},
    {2469,2},
    {2471,2},
    {2473,2},
    {2475,2},
    {2477,2},
    {2479,2},
    {2481,2},
    {2483,2},
    {2485,2},
    {2487,2},
    {2489,2},
    {2491,2},
    {2493,2},
    {2495,2},
    {2497,2},
    {2499,2},
    {2501,3},
    {2504,2},
    {2506,2},
    {2508,2},
    {2510,2},
    {2512,2},
    {2514,2},
    {2516,2},
    {2518,2},
    {2520,2},
    {2522,2},
    {2524,2},
    {2526,2},
    {2528,2},
    {2530,2},
    {2532,2},
    {2534,3},
    {2537,2},
    {2539,3},
    {2542,3},
    {2545,3},
    {2548,2},
    {2550,2},
    {2552,3},
    {2555,2},
    {2557,2},
    {2559,2},
    {2561,2},
    {2563,2},
    {2565,2},
    {2567,2},
    {2569,2},
    {2571,2},
    {2573,2},
    {2575,2},
    {2577,2},
    {2579,2},
    {2581,2},
    {2583,2},
    {2585,2},
    {2587,2},
    {2589,2},
    {2591,2},
    {2593,2},
    {2595,2},
    {2597,2},
    {2599,2},
    {2601,2},
    {2603,3},
    {2606,3},
    {2609,3},
    {2612,3},
    {2615,2},
    {2617,2},
    {2619,2},
    {2621,2},
    {2623,2},
    {2625,2},
    {2627,2},
    {2629,2},
    {2631,2},
    {2633,2},
    {2635,2},
    {2637,2},
    {2639,2},
    {2641,3},
    {2644,2},
    {2646,2},
    {2648,2},
    {2650,2},
    {2652,2},
    {2654,2},
    {2656,3},
    {2659,3},
    {2662,2},
    {2664,2},
    {2666,2},
    {2668,3},
    {2671,2},
    {2673,2},
    {2675,2},
    {2677,2},
    {2679,3},
    {2682,2},
    {2684,2},
    {2686,2},
    {2688,2},
    {2690,2},
    {2692,2},
    {2694,2},
    {2696,2},
    {2698,2},
    {2700,2},
    {2702,2},
    {2704,2},
    {2706,3},
    {2709,2},
    {2711,2},
    {2713,2},
    {2715,2},
    {2717,2},
    {2719,3},
    {2722,2},
    {2724,3},
    {2727,3},
    {2730,3},
    {2733,2},
    {2735,2},
    {2737,2},
    {2739,2},
    {2741,2},
    {2743,2},
    {2745,2},
    {2747,2},
    {2749,2},
    {2751,2},
    {2753,2},
    {2755,2},
    {2757,2},
    {2759,2},
    {2761,2},
    {2763,2},
    {2765,2},
    {2767,2},
    {2769,2},
    {2771,2},
    {2773,2},
    {2775,2},
    {2777,3},
    {2780,2},
    {2782,3},
    {2785,2},
    {2787,3},
    {2790,2},
    {2792,3},
    {2795,2},
    {2797,3},
    {2800,3},
    {2803,3},
    {2806,2},
    {2808,3},
    {2811,3},
    {2814,3},
    {2817,3},
    {2820,3},
    {2823,3},
    {2826,3},
    {2829,3},
    {2832,2},
    {2834,2},
    {2836,2},
    {2838,3},
    {2841,2},
    {2843,2},
    {2845,3},
    {2848,2},
    {2850,2},
    {2852,2},
    {2854,2},
    {2856,2},
    {2858,2},
    {2860,2},
    {2862,2},
    {2864,2},
    {2866,3},
    {2869,3},
    {2872,2},
    {2874,2},
    {2876,3},
    {2879,3},
    {2882,2},
    {2884,2},
    {2886,2},
    {2888,2},
    {2890,3},
    {2893,3},
    {2896,2},
    {2898,2},
    {2900,2},
    {2902,2},
    {2904,2},
    {2906,2},
    {2908,2},
    {2910,2},
    {2912,2},
    {2914,2},
    {2916,2},
    {2918,3},
    {2921,2},
    {2923,2},
    {2925,2},
    {2927,2},
    {2929,3},
    {2932,3},
    {2935,3},
    {2938,2},
    {2940,2},
    {2942,2},
    {2944,2},
    {2946,2},
    {2948,2},
    {2950,2},
    {2952,2},
    {2954,2},
    {2956,2},
    {2958,2},
    {2960,2},
    {2962,2},
    {2964,2},
    {2966,3},
    {2969,3},
    {2972,3},
    {2975,2},
    {2977,2},
    {2979,2},
    {2981,2},
    {2983,3},
    {2986,2},
    {2988,2},
    {2990,2},
    {2992,2},
    {2994,2},
    {2996,2},
    {2998,2},
    {3000,2},
    {3002,2},
    {3004,2},
    {3006,2},
    {3008,3},
    {3011,3},
    {3014,2},
    {3016,2},
    {3018,2},
    {3020,2},
    {3022,2},
    {3024,2},
    {3026,2},
    {3028,2},
    {3030,2},
    {3032,2},
    {3034,2},
    {3036,2},
    {3038,2},
    {3040,2},
    {3042,2},
    {3044,2},
    {3046,3},
    {3049,3},
    {3052,2},
    {3054,2},
    {3056,3},
    {3059,2},
    {3061,2},
    {3063,2},
    {3065,2},
    {3067,2},
    {3069,2},
    {3071,2},
    {3073,2},
    {3075,2},
    {3077,2},
    {3079,2},
    {3081,2},
    {3083,3},
    {3086,2},
    {3088,2},
    {3090,3},
    {3093,2},
    {3095,2},
    {3097,2},
    {3099,2},
    {3101,2},
    {3103,2},
    {3105,2},
    {3107,2},
    {3109,2},
    {3111,2},
    {3113,2},
    {3115,2},
    {3117,2},
    {3119,2},
    {3121,2},
    {3123,2},
    {3125,2},
    {3127,2},
    {3129,2},
    {3131,2},
    {3133,3},
    {3136,2},
    {3138,2},
    {3140,3},
    {3143,2},
    {3145,2},
    {3147,2},
    {3149,2},
    {3151,2},
    {3153,2},
    {3155,2},
    {3157,3},
    {3160,2},
    {3162,2},
    {3164,2},
    {3166,2},
    {3168,2},
    {3170,2},
    {3172,2},
    {3174,2},
    {3176,3},
    {3179,3},
    {3182,3},
    {3185,2},
    {3187,3},
    {3190,2},
    {3192,2},
    {3194,2},
    {3196,2},
    {3198,2},
    {3200,2},
    {3202,2},
    {3204,2},
    {3206,2},
    {3208,3},
    {3211,3},
    {3214,3},
    {3217,3},
    {3220,2},
    {3222,3},
    {3225,3},
    {3228,3},
    {3231,3},
    {3234,3},
    {3237,2},
    {3239,3},
    {3242,2},
    {3244,2},
    {3246,3},
    {3249,3},
    {3252,2},
    {3254,2},
    {3256,3},
    {3259,2},
    {3261,3},
    {3264,3},
    {3267,3},
    {3270,3},
    {3273,2},
    {3275,2},
    {3277,2},
    {3279,2},
    {3281,3},
    {3284,3},
    {3287,2},
    {3289,3},
    {3292,2},
    {3294,3},
    {3297,2},
    {3299,2},
    {3301,2},
    {3303,2},
    {3305,3},
    {3308,3},
    {3311,2},
    {3313,2},
    {3315,2},
    {3317,2},
    {3319,2},
    {3321,2},
    {3323,2},
    {3325,2},
    {3327,3},
    {3330,2},
    {3332,2},
    {3334,2},
    {3336,2},
    {3338,2},
    {3340,2},
    {3342,2},
    {3344,2},
    {3346,2},
    {3348,2},
    {3350,2},
    {3352,3},
    {3355,2},
    {3357,2},
    {3359,2},
    {3361,2},
    {3363,2},
    {3365,3},
    {3368,2},
    {3370,2},
    {3372,2},
    {3374,2},
    {3376,2},
    {3378,2},
    {3380,2},
    {3382,3},
    {3385,2},
    {3387,2},
    {3389,2},
    {3391,2},
    {3393,2},
    {3395,2},
    {3397,2},
    {3399,2},
    {3401,3},
    {3404,3},
    {3407,2},
    {3409,2},
    {3411,2},
    {3413,2},
    {3415,3},
    {3418,2},
    {3420,2},
    {3422,2},
    {3424,2},
    {3426,3},
    {3429,3},
    {3432,2},
    {3434,2},
    {3436,2},
    {3438,2},
    {3440,2},
    {3442,3},
    {3445,2},
    {3447,2},
    {3449,2},
    {3451,2},
    {3453,2},
    {3455,2},
    {3457,2},
    {3459,2},
    {3461,2},
    {3463,2},
    {3465,2},
    {3467,2},
    {3469,3},
    {3472,2},
    {3474,2},
    {3476,2},
    {3478,2},
    {3480,2},
    {3482,2},
    {3484,2},
    {3486,2},
    {3488,3},
    {3491,2},
    {3493,3},
    {3496,2},
    {3498,2},
    {3500,3},
    {3503,2},
    {3505,3},
    {3508,2},
    {3510,2},
    {3512,2},
    {3514,2},
    {3516,2},
    {3518,2},
    {3520,2},
    {3522,2},
    {3524,2},
    {3526,2},
    {3528,2},
    {3530,2},
    {3532,2},
    {3534,2},
    {3536,2},
    {3538,2},
    {3540,2},
    {3542,2},
    {3544,2},
    {3546,2},
    {3548,2},
    {3550,2},
    {3552,2},
    {3554,2},
    {3556,2},
    {3558,2},
    {3560,2},
    {3562,2},
    {3564,2},
    {3566,2},
    {3568,2},
    {3570,2},
    {3572,2},
    {3574,2},
    {3576,2},
    {3578,3},
    {3581,2},
    {3583,2},
    {3585,3},
    {3588,3},
    {3591,3},
    {3594,2},
    {3596,2},
    {3598,2},
    {3600,3},
    {3603,3},
    {3606,2},
    {3608,3},
    {3611,2},
    {3613,2},
    {3615,2},
    {3617,2},
    {3619,2},
    {3621,2},
    {3623,2},
    {3625,3},
    {3628,3},
    {3631,2},
    {3633,2},
    {3635,2},
    {3637,2},
    {3639,2},
    {3641,2},
    {3643,2},
    {3645,3},
    {3648,2},
    {3650,2},
    {3652,3},
    {3655,2},
    {3657,2},
    {3659,3},
    {3662,3},
    {3665,3},
    {3668,2},
    {3670,2},
    {3672,2},
    {3674,2},
    {3676,2},
    {3678,2},
    {3680,2},
    {3682,2},
    {3684,2},
    {3686,2},
    {3688,2},
    {3690,2},
    {3692,2},
    {3694,2},
    {3696,2},
    {3698,2},
    {3700,3},
    {3703,2},
    {3705,2},
    {3707,2},
    {3709,2},
    {3711,2},
    {3713,2},
    {3715,2},
    {3717,2},
    {3719,2},
    {3721,2},
    {3723,3},
    {3726,2},
    {3728,2},
    {3730,2},
    {3732,2},
    {3734,2},
    {3736,2},
    {3738,3},
    {3741,2},
    {3743,2},
    {3745,2},
    {3747,2},
    {3749,2},
    {3751,3},
    {3754,2},
    {3756,2},
    {3758,2},
    {3760,2},
    {3762,2},
    {3764,2},
    {3766,2},
    {3768,2},
    {3770,2},
    {3772,2},
    {3774,2},
    {3776,2},
    {3778,2},
    {3780,2},
    {3782,2},
    {3784,2},
    {3786,2},
    {3788,2},
    {3790,2},
    {3792,2},
    {3794,2},
    {3796,2},
    {3798,2},
    {3800,2},
    {3802,3},
    {3805,2},
    {3807,2},
    {3809,2},
    {3811,2},
    {3813,2},
    {3815,2},
    {3817,2},
    {3819,2},
    {3821,2},
    {3823,2},
    {3825,2},
    {3827,3},
    {3830,3},
    {3833,2},
    {3835,3},
    {3838,2},
    {3840,3},
    {3843,3},
    {3846,2},
    {3848,2},
    {3850,2},
    {3852,2},
    {3854,2},
    {3856,2},
    {3858,2},
    {3860,2},
    {3862,2},
    {3864,2},
    {3866,2},
    {3868,2},
    {3870,2},
    {3872,2},
    {3874,2},
    {3876,2},
    {3878,3},
    {3881,2},
    {3883,2},
    {3885,3},
    {3888,2},
    {3890,3},
    {3893,2},
    {3895,2},
    {3897,2},
    {3899,2},
    {3901,2},
    {3903,2},
    {3905,2},
    {3907,2},
    {3909,3},
    {3912,2},
    {3914,2},
    {3916,2},
    {3918,2},
    {3920,3},
    {3923,2},
    {3925,2},
    {3927,2},
    {3929,2},
    {3931,3},
    {3934,2},
    {3936,2},
    {3938,3},
    {3941,2},
    {3943,2},
    {3945,3},
    {3948,2},
    {3950,2},
    {3952,2},
    {3954,3},
    {3957,3},
    {3960,2},
    {3962,2},
    {3964,2},
    {3966,2},
    {3968,2},
    {3970,2},
    {3972,2},
    {3974,2},
    {3976,3},
    {3979,2},
    {3981,2},
    {3983,3},
    {3986,2},
    {3988,2},
    {3990,2},
    {3992,3},
    {3995,3},
    {3998,2},
    {4000,3},
    {4003,3},
    {4006,2},
    {4008,2},
    {4010,2},
    {4012,2},
    {4014,2},
    {4016,2},
    {4018,2},
    {4020,2},
    {4022,2},
    {4024,2},
    {4026,2},
    {4028,2},
    {4030,2},
    {4032,2},
    {4034,2},
    {4036,2},
    {4038,2},
    {4040,2},
    {4042,2},
    {4044,2},
    {4046,3},
    {4049,2},
    {4051,2},
    {4053,2},
    {4055,2},
    {4057,2},
    {4059,2},
    {4061,2},
    {4063,2},
    {4065,2},
    {4067,2},
    {4069,2},
    {4071,3},
    {4074,2},
    {4076,2},
    {4078,2},
    {4080,2},
    {4082,2},
    {4084,3},
    {4087,2},
    {4089,2},
    {4091,3},
    {4094,3},
    {4097,2},
    {4099,2},
    {4101,2},
    {4103,2},
    {4105,2},
    {4107,2},
    {4109,2},
    {4111,3},
    {4114,3},
    {4117,2},
    {4119,2},
    {4121,2},
    {4123,2},
    {4125,2},
    {4127,2},
    {4129,3},
    {4132,3},
    {4135,2},
    {4137,2},
    {4139,2},
    {4141,2},
    {4143,2},
    {4145,2},
    {4147,2},
    {4149,2},
    {4151,2},
    {4153,2},
    {4155,2},
    {4157,3},
    {4160,3},
    {4163,3},
    {4166,2},
    {4168,3},
    {4171,2},
    {4173,2},
    {4175,2},
    {4177,2},
    {4179,2},
    {4181,2},
    {4183,2},
    {4185,2},
    {4187,2},
    {4189,2},
    {4191,2},
    {4193,2},
    {4195,2},
    {4197,2},
    {4199,2},
    {4201,2},
    {4203,2},
    {4205,2},
    {4207,2},
    {4209,2},
    {4211,2},
    {4213,2},
    {4215,3},
    {4218,2},
    {4220,2},
    {4222,2},
    {4224,2},
    {4226,2},
    {4228,3},
    {4231,3},
    {4234,2},
    {4236,3},
    {4239,3},
    {4242,3},
    {4245,2},
    {4247,2},
    {4249,2},
    {4251,2},
    {4253,3},
    {4256,2},
    {4258,3},
    {4261,2},
    {4263,2},
    {4265,2},
    {4267,2},
    {4269,3},
    {4272,2},
    {4274,2},
    {4276,2},
    {4278,3},
    {4281,2},
    {4283,2},
    {4285,2},
    {4287,2},
    {4289,2},
    {4291,2},
    {4293,2},
    {4295,2},
    {4297,2},
    {4299,2},
    {4301,3},
    {4304,2},
    {4306,2},
    {4308,2},
    {4310,2},
    {4312,2},
    {4314,2},
    {4316,3},
    {4319,2},
    {4321,2},
    {4323,2},
    {4325,2},
    {4327,2},
    {4329,2},
    {4331,3},
    {4334,2},
    {4336,2},
    {4338,2},
    {4340,2},
    {4342,2},
    {4344,2},
    {4346,2},
    {4348,2},
    {4350,2},
    {4352,2},
    {4354,3},
    {4357,3},
    {4360,3},
    {4363,2},
    {4365,2},
    {4367,2},
    {4369,3},
    {4372,2},
    {4374,2},
    {4376,2},
    {4378,2},
    {4380,2},
    {4382,3},
    {4385,2},
    {4387,3},
    {4390,2},
    {4392,3},
    {4395,3},
    {4398,3},
    {4401,2},
    {4403,2},
    {4405,2},
    {4407,3},
    {4410,2},
    {4412,2},
    {4414,2},
    {4416,2},
    {4418,2},
    {4420,2},
    {4422,2},
    {4424,2},
    {4426,2},
    {4428,2},
    {4430,3},
    {4433,2},
    {4435,2},
    {4437,3},
    {4440,3},
    {4443,3},
    {4446,3},
    {4449,2},
    {4451,2},
    {4453,2},
    {4455,3},
    {4458,3},
    {4461,2},
    {4463,2},
    {4465,2},
    {4467,2},
    {4469,2},
    {4471,2},
    {4473,2},
    {4475,2},
    {4477,2},
    {4479,2},
    {4481,2},
    {4483,2},
    {4485,2},
    {4487,3},
    {4490,2},
    {4492,2},
    {4494,2},
    {4496,2},
    {4498,2},
    {4500,3},
    {4503,2},
    {4505,2},
    {4507,3},
    {4510,2},
    {4512,3},
    {4515,3},
    {4518,3},
    {4521,2},
    {4523,3},
    {4526,2},
    {4528,2},
    {4530,2},
    {4532,2},
    {4534,2},
    {4536,2},
    {4538,2},
    {4540,3},
    {4543,2},
    {4545,2},
    {4547,2},
    {4549,2},
    {4551,3},
    {4554,3},
    {4557,3},
    {4560,3},
    {4563,2},
    {4565,2},
    {4567,3},
    {4570,3},
    {4573,2},
    {4575,2},
    {4577,2},
    {4579,2},
    {4581,2},
    {4583,3},
    {4586,3},
    {4589,3},
    {4592,3},
    {4595,3},
    {4598,2},
    {4600,2},
    {4602,2},
    {4604,2},
    {4606,2},
    {4608,2},
    {4610,2},
    {4612,2},
    {4614,2},
    {4616,2},
    {4618,2},
    {4620,2},
    {4622,2},
    {4624,2},
    {4626,2},
    {4628,2},
    {4630,2},
    {4632,2},
    {4634,2},
    {4636,2},
    {4638,2},
    {4640,2},
    {4642,2},
    {4644,2},
    {4646,2},
    {4648,2},
    {4650,2},
    {4652,2},
    {4654,2},
    {4656,2},
    {4658,2},
    {4660,2},
    {4662,2},
    {4664,2},
    {4666,2},
    {4668,3},
    {4671,2},
    {4673,2},
    {4675,2},
    {4677,3},
    {4680,2},
    {4682,2},
    {4684,2},
    {4686,2},
    {4688,2},
    {4690,2},
    {4692,3},
    {4695,2},
    {4697,2},
    {4699,2},
    {4701,2},
    {4703,2},
    {4705,2},
    {4707,2},
    {4709,2},
    {4711,2},
    {4713,2},
    {4715,3},
    {4718,3},
    {4721,3},
    {4724,3},
    {4727,2},
    {4729,2},
    {4731,3},
    {4734,2},
    {4736,2},
    {4738,2},
    {4740,3},
    {4743,2},
    {4745,2},
    {4747,2},
    {4749,2},
    {4751,2},
    {4753,2},
    {4755,3},
    {4758,2},
    {4760,2},
    {4762,2},
    {4764,2},
    {4766,3},
    {4769,2},
    {4771,2},
    {4773,3},
    {4776,2},
    {4778,2},
    {4780,3},
    {4783,2},
    {4785,2},
    {4787,2},
    {4789,2},
    {4791,3},
    {4794,2},
    {4796,3},
    {4799,2},
    {4801,2},
    {4803,2},
    {4805,2},
    {4807,3},
    {4810,3},
    {4813,3},
    {4816,2},
    {4818,2},
    {4820,2},
    {4822,2},
    {4824,2},
    {4826,2},
    {4828,2},
    {4830,2},
    {4832,2},
    {4834,2},
    {4836,2},
    {4838,2},
    {4840,2},
    {4842,2},
    {4844,2},
    {4846,2},
    {4848,2},
    {4850,2},
    {4852,2},
    {4854,2},
    {4856,2},
    {4858,2},
    {4860,2},
    {4862,3},
    {4865,2},
    {4867,2},
    {4869,2},
    {4871,2},
    {4873,2},
    {4875,2},
    {4877,2},
    {4879,3},
    {4882,2},
    {4884,2},
    {4886,2},
    {4888,2},
    {4890,2},
    {4892,2},
    {4894,3},
    {4897,2},
    {4899,2},
    {4901,2},
    {4903,2},
    {4905,2},
    {4907,2},
    {4909,3},
    {4912,3},
    {4915,2},
    {4917,2},
    {4919,2},
    {4921,2},
    {4923,2},
    {4925,2},
    {4927,2},
    {4929,2},
    {4931,2},
    {4933,2},
    {4935,3},
    {4938,3},
    {4941,2},
    {4943,2},
    {4945,2},
    {4947,2},
    {4949,2},
    {4951,2},
    {4953,2},
    {4955,3},
    {4958,2},
    {4960,3},
    {4963,2},
    {4965,2},
    {4967,3},
    {4970,3},
    {4973,2},
    {4975,2},
    {4977,2},
    {4979,2},
    {4981,2},
    {4983,2},
    {4985,2},
    {4987,3},
    {4990,2},
    {4992,3},
    {4995,3},
    {4998,3},
    {5001,3},
    {5004,2},
    {5006,2},
    {5008,2},
    {5010,2},
    {5012,2},
    {5014,2},
    {5016,2},
    {5018,2},
    {5020,2},
    {5022,2},
    {5024,2},
    {5026,2},
    {5028,2},
    {5030,2},
    {5032,2},
    {5034,2},
    {5036,2},
    {5038,2},
    {5040,2},
    {5042,2},
    {5044,2},
    {5046,2},
    {5048,2},
    {5050,2},
    {5052,2},
    {5054,3},
    {5057,2},
    {5059,3},
    {5062,3},
    {5065,3},
    {5068,2},
    {5070,2},
    {5072,2},
    {5074,2},
    {5076,2},
    {5078,2},
    {5080,3},
    {5083,2},
    {5085,2},
    {5087,2},
    {5089,2},
    {5091,2},
    {5093,2},
    {5095,2},
    {5097,3},
    {5100,3},
    {5103,3},
    {5106,2},
    {5108,3},
    {5111,2},
    {5113,2},
    {5115,2},
    {5117,2},
    {5119,3},
    {5122,3},
    {5125,2},
    {5127,2},
    {5129,3},
    {5132,3},
    {5135,2},
    {5137,2},
    {5139,3},
    {5142,2},
    {5144,3},
    {5147,2},
    {5149,2},
    {5151,2},
    {5153,2},
    {5155,2},
    {5157,2},
    {5159,2},
    {5161,2},
    {5163,3},
    {5166,2},
    {5168,2},
    {5170,3},
    {5173,3},
    {5176,2},
    {5178,2},
    {5180,2},
    {5182,2},
    {5184,3},
    {5187,2},
    {5189,2},
    {5191,2},
    {5193,3},
    {5196,2},
    {5198,2},
    {5200,2},
    {5202,3},
    {5205,3},
    {5208,2},
    {5210,2},
    {5212,3},
    {5215,2},
    {5217,2},
    {5219,2},
    {5221,2},
    {5223,2},
    {5225,2},
    {5227,2},
    {5229,2},
    {5231,3},
    {5234,2},
    {5236,2},
    {5238,2},
    {5240,2},
    {5242,2},
    {5244,2},
    {5246,2},
    {5248,2},
    {5250,2},
    {5252,2},
    {5254,2},
    {5256,2},
    {5258,2},
    {5260,2},
    {5262,2},
    {5264,2},
    {5266,3},
    {5269,2},
    {5271,2},
    {5273,2},
    {5275,2},
    {5277,2},
    {5279,2},
    {5281,2},
    {5283,2},
    {5285,2},
    {5287,2},
    {5289,2},
    {5291,2},
    {5293,3},
    {5296,2},
    {5298,2},
    {5300,3},
    {5303,3},
    {5306,2},
    {5308,2},
    {5310,2},
    {5312,3},
    {5315,2},
    {5317,2},
    {5319,3},
    {5322,3},
    {5325,3},
    {5328,2},
    {5330,2},
    {5332,3},
    {5335,2},
    {5337,2},
    {5339,2},
    {5341,3},
    {5344,2},
    {5346,2},
    {5348,3},
    {5351,2},
    {5353,2},
    {5355,2},
    {5357,2},
    {5359,2},
    {5361,2},
    {5363,2},
    {5365,3},
    {5368,3},
    {5371,2},
    {5373,2},
    {5375,3},
    {5378,2},
    {5380,2},
    {5382,3},
    {5385,2},
    {5387,2},
    {5389,2},
    {5391,2},
    {5393,2},
    {5395,2},
    {5397,2},
    {5399,2},
    {5401,2},
    {5403,2},
    {5405,2},
    {5407,2},
    {5409,2},
    {5411,2},
    {5413,2},
    {5415,3},
    {5418,2},
    {5420,2},
    {5422,2},
    {5424,2},
    {5426,2},
    {5428,3},
    {5431,2},
    {5433,2},
    {5435,2},
    {5437,2},
    {5439,3},
    {5442,3},
    {5445,3},
    {5448,3},
    {5451,2},
    {5453,2},
    {5455,3},
    {5458,2},
    {5460,2},
    {5462,2},
    {5464,2},
    {5466,3},
    {5469,2},
    {5471,2},
    {5473,2},
    {5475,2},
    {5477,2},
    {5479,2},
    {5481,2},
    {5483,2},
    {5485,3},
    {5488,3},
    {5491,2},
    {5493,3},
    {5496,2},
    {5498,2},
    {5500,2},
    {5502,2},
    {5504,2},
    {5506,2},
    {5508,2},
    {5510,2},
    {5512,2},
    {5514,2},
    {5516,2},
    {5518,2},
    {5520,2},
    {5522,2},
    {5524,2},
    {5526,2},
    {5528,2},
    {5530,2},
    {5532,2},
    {5534,2},
    {5536,2},
    {5538,3},
    {5541,3},
    {5544,3},
    {5547,2},
    {5549,3},
    {5552,3},
    {5555,2},
    {5557,3},
    {5560,3},
    {5563,3},
    {5566,2},
    {5568,2},
    {5570,2},
    {5572,2},
    {5574,2},
    {5576,2},
    {5578,2},
    {5580,2},
    {5582,3},
    {5585,2},
    {5587,3},
    {5590,2},
    {5592,2},
    {5594,2},
    {5596,2},
    {5598,2},
    {5600,2},
    {5602,2},
    {5604,2},
    {5606,2},
    {5608,2},
    {5610,2},
    {5612,2},
    {5614,3},
    {5617,2},
    {5619,2},
    {5621,2},
    {5623,2},
    {5625,2},
    {5627,2},
    {5629,2},
    {5631,2},
    {5633,2},
    {5635,2},
    {5637,2},
    {5639,3},
    {5642,3},
    {5645,3},
    {5648,3},
    {5651,3},
    {5654,2},
    {5656,2},
    {5658,3},
    {5661,2},
    {5663,3},
    {5666,3},
    {5669,2},
    {5671,3},
    {5674,2},
    {5676,2},
    {5678,3},
    {5681,2},
    {5683,3},
    {5686,3},
    {5689,2},
    {5691,2},
    {5693,2},
    {5695,2},
    {5697,2},
    {5699,2},
    {5701,2},
    {5703,2},
    {5705,2},
    {5707,3},
    {5710,2},
    {5712,2},
    {5714,3},
    {5717,3},
    {5720,2},
    {5722,2},
    {5724,2},
    {5726,3},
    {5729,2},
    {5731,2},
    {5733,2},
    {5735,2},
    {5737,2},
    {5739,2},
    {5741,2},
    {5743,2},
    {5745,2},
    {5747,3},
    {5750,2},
    {5752,2},
    {5754,2},
    {5756,2},
    {5758,2},
    {5760,2},
    {5762,2},
    {5764,2},
    {5766,2},
    {5768,2},
    {5770,2},
    {5772,2},
    {5774,2},
    {5776,2},
    {5778,3},
    {5781,3},
    {5784,2},
    {5786,2},
    {5788,3},
    {5791,3},
    {5794,2},
    {5796,3},
    {5799,2},
    {5801,2},
    {5803,2},
    {5805,2},
    {5807,3},
    {5810,2},
    {5812,2},
    {5814,3},
    {5817,2},
    {5819,2},
    {5821,2},
    {5823,2},
    {5825,2},
    {5827,2},
    {5829,2},
    {5831,2},
    {5833,2},
    {5835,2},
    {5837,2},
    {5839,2},
    {5841,2},
    {5843,3},
    {5846,3},
    {5849,2},
    {5851,2},
    {5853,3},
    {5856,3},
    {5859,2},
    {5861,2},
    {5863,2},
    {5865,3},
    {5868,2},
    {5870,2},
    {5872,2},
    {5874,2},
    {5876,2},
    {5878,2},
    {5880,2},
    {5882,2},
    {5884,2},
    {5886,2},
    {5888,2},
    {5890,2},
    {5892,2},
    {5894,2},
    {5896,2},
    {5898,2},
    {5900,2},
    {5902,2},
    {5904,2},
    {5906,2},
    {5908,2},
    {5910,2},
    {5912,2},
    {5914,2},
    {5916,2},
    {5918,2},
    {5920,3},
    {5923,3},
    {5926,2},
    {5928,2},
    {5930,2},
    {5932,3},
    {5935,2},
    {5937,2},
    {5939,2},
    {5941,2},
    {5943,2},
    {5945,2},
    {5947,3},
    {5950,2},
    {5952,2},
    {5954,2},
    {5956,2},
    {5958,3},
    {5961,2},
    {5963,2},
    {5965,2},
    {5967,2},
    {5969,3},
    {5972,2},
    {5974,2},
    {5976,2},
    {5978,2},
    {5980,2},
    {5982,2},
    {5984,2},
    {5986,2},
    {5988,2},
    {5990,2},
    {5992,2},
    {5994,2},
    {5996,2},
    {5998,2},
    {6000,2},
    {6002,2},
    {6004,2},
    {6006,2},
    {6008,2},
    {6010,2},
    {6012,2},
    {6014,2},
    {6016,2},
    {6018,2},
    {6020,2},
    {6022,2},
    {6024,2},
    {6026,2},
    {6028,3},
    {6031,2},
    {6033,3},
    {6036,2},
    {6038,2},
    {6040,2},
    {6042,2},
    {6044,2},
    {6046,2},
    {6048,2},
    {6050,2},
    {6052,2},
    {6054,3},
    {6057,3},
    {6060,3},
    {6063,2},
    {6065,2},
    {6067,3},
    {6070,2},
    {6072,3},
    {6075,3},
    {6078,3},
    {6081,3},
    {6084,2},
    {6086,2},
    {6088,2},
    {6090,2},
    {6092,2},
    {6094,2},
    {6096,3},
    {6099,2},
    {6101,2},
    {6103,2},
    {6105,2},
    {6107,2},
    {6109,2},
    {6111,2},
    {6113,3},
    {6116,3},
    {6119,2},
    {6121,3},
    {6124,3},
    {6127,3},
    {6130,3},
    {6133,3},
    {6136,2},
    {6138,2},
    {6140,2},
    {6142,2},
    {6144,2},
    {6146,2},
    {6148,2},
    {6150,2},
    {6152,2},
    {6154,2},
    {6156,2},
    {6158,2},
    {6160,2},
    {6162,2},
    {6164,3},
    {6167,3},
    {6170,2},
    {6172,2},
    {6174,2},
    {6176,2},
    {6178,2},
    {6180,2},
    {6182,2},
    {6184,2},
    {6186,3},
    {6189,2},
    {6191,2},
    {6193,2},
    {6195,2},
    {6197,2},
    {6199,3},
    {6202,2},
    {6204,2},
    {6206,2},
    {6208,2},
    {6210,2},
    {6212,3},
    {6215,2},
    {6217,2},
    {6219,2},
    {6221,2},
    {6223,2},
    {6225,2},
    {6227,2},
    {6229,3},
    {6232,2},
    {6234,2},
    {6236,2},
    {6238,2},
    {6240,3},
    {6243,2},
    {6245,2},
    {6247,2},
    {6249,2},
    {6251,2},
    {6253,3},
    {6256,3},
    {6259,2},
    {6261,2},
    {6263,2},
    {6265,2},
    {6267,2},
    {6269,2},
    {6271,2},
    {6273,3},
    {6276,2},
    {6278,2},
    {6280,2},
    {6282,2},
    {6284,2},
    {6286,2},
    {6288,2},
    {6290,2},
    {6292,3},
    {6295,3},
    {6298,3},
    {6301,3},
    {6304,3},
    {6307,3},
    {6310,3},
    {6313,3},
    {6316,3},
    {6319,2},
    {6321,2},
    {6323,2},
    {6325,2},
    {6327,2},
    {6329,2},
    {6331,2},
    {6333,2},
    {6335,2},
    {6337,2},
    {6339,3},
    {6342,3},
    {6345,2},
    {6347,2},
    {6349,3},
    {6352,3},
    {6355,2},
    {6357,3},
    {6360,2},
    {6362,2},
    {6364,2},
    {6366,2},
    {6368,2},
    {6370,2},
    {6372,2},
    {6374,2},
    {6376,2},
    {6378,2},
    {6380,3},
};
static const haar_node_t haar_nodes[] = {
    {0,-0.031511999666690826,2.0875380039215088,-2.217210054397583},
    {1,0.012396000325679779,-1.863394021987915,1.3272049427032471},
    {2,0.021927999332547188,-1.5105249881744385,1.0625729560852051},
    {3,0.0057529998011887074,-0.87463897466659546,1.1760339736938477},
    {4,0.015014000236988068,-0.7794569730758667,1.260841965675354},
    {5,0.099371001124382019,0.55751299858093262,-1.8743000030517578},
    {6,0.0027340000960975885,-1.6911929845809937,0.44009700417518616},
    {7,-0.018859000876545906,-1.4769539833068848,0.44350099563598633},
    {8,0.0059739998541772366,-0.85909199714660645,0.85255599021911621},
    {9,-0.021110000088810921,1.2435649633407593,-1.5713009834289551},
    {10,0.02035599946975708,-1.6204780340194702,1.1817760467529297},
    {11,0.021308999508619308,-1.9415930509567261,0.70069098472595215},
    {12,0.091660000383853912,-0.55670100450515747,1.7284419536590576},
    {13,0.036288000643253326,0.26763799786567688,-2.1831810474395752},
    {14,-0.019109999760985374,-2.6730210781097412,0.45670801401138306},
    {15,0.0082539999857544899,-1.0852910280227661,0.53564202785491943},
    {16,0.018355000764131546,-0.35200199484825134,0.9333919882774353},
    {17,-0.0070569999516010284,0.92782098054885864,-0.66349899768829346},
    {18,-0.0098770000040531158,1.1577470302581787,-0.29774799942970276},
    {19,0.015814000740647316,-0.41960600018501282,1.3576040267944336},
    {20,-0.02070000022649765,1.4590020179748535,-0.197393998503685},
    {21,-0.13760800659656525,1.1186759471893311,-0.52915501594543457},
    {22,0.014318999834358692,-0.35127198696136475,1.1440860033035278},
    {23,0.010253000073134899,-0.60850602388381958,0.77098500728607178},
    {24,0.091508001089096069,0.38817799091339111,-1.5122940540313721},
    {25,0.069747000932693481,-1.0130879878997803,1.4687349796295166},
    {26,0.031502999365329742,-1.6463639736175537,1.0000629425048828},
    {27,0.014260999858379364,0.46480301022529602,-1.5959889888763428},
    {28,0.014453000389039516,-0.65511900186538696,0.83021801710128784},
    {29,-0.0030509999487549067,-1.398231029510498,0.42550599575042725},
    {30,0.032722998410463333,-0.50702601671218872,1.0526109933853149},
    {31,-0.0072960001416504383,0.3635689914226532,-1.3464889526367188},
    {32,0.050425000488758087,-0.30461400747299194,1.4504129886627197},
    {33,0.046879000961780548,-0.40286201238632202,1.2145609855651855},
    {34,-0.069358997046947479,1.0539360046386719,-0.45719701051712036},
    {35,-0.049033999443054199,-1.6253089904785156,0.15378999710083008},
    {36,0.084827996790409088,0.28402999043464661,-1.5662059783935547},
    {37,-0.0017229999648407102,-1.0147459506988525,0.23294800519943237},
    {38,0.11562199890613556,-0.16732899844646454,1.2804069519042969},
    {39,-0.051279999315738678,1.5162390470504761,-0.30271100997924805},
    {40,-0.042706999927759171,1.7631920576095581,-0.051832001656293869},
    {41,0.37178099155426025,-0.31389200687408447,1.5357979536056519},
    {42,0.019412999972701073,-0.10017599910497665,0.93655401468276978},
    {43,0.017439000308513641,-0.40379899740219116,0.96293002367019653},
    {44,0.039638999849557877,0.17039099335670471,-2.960299015045166},
    {45,-0.0091469995677471161,0.88786798715591431,-0.43818700313568115},
    {46,0.0017219999572262168,-0.37218600511550903,0.40018901228904724},
    {47,0.030231000855565071,0.065924003720283508,-2.6469180583953857},
    {48,-0.07879599928855896,-1.7491459846496582,0.28475299477577209},
    {49,0.0021110000088810921,-0.93908101320266724,0.23205199837684631},
    {50,0.027091000229120255,-0.052664000540971756,1.0756820440292358},
    {51,-0.044964998960494995,-1.8294479846954346,0.099561996757984161},
    {52,-0.065701000392436981,1.1558510065078735,-1.0716359615325928},
    {53,0.015839999541640282,-1.5634720325469971,0.76877099275588989},
    {54,0.14570899307727814,-0.57450097799301147,1.3808720111846924},
    {55,0.0061389999464154243,-1.4570560455322266,0.51610302925109863},
    {56,0.0067179999314248562,-0.83533602952957153,0.58522200584411621},
    {57,0.018518000841140747,-0.31312099099159241,1.1696679592132568},
    {58,0.019958000630140305,-0.43442600965499878,0.95446902513504028},
    {59,-0.27755001187324524,1.4906179904937744,-0.13815900683403015},
    {60,0.0091859996318817139,-0.96361500024795532,0.27665498852729797},
    {61,-0.037737999111413956,-2.4464108943939209,0.23619599640369415},
    {62,0.018463000655174255,0.17539200186729431,-1.3423130512237549},
    {63,-0.011114999651908875,0.48710799217224121,-0.89851897954940796},
    {64,0.033927999436855316,0.17874200642108917,-1.634227991104126},
    {65,-0.035649001598358154,-1.9607399702072144,0.18102499842643738},
    {66,-0.01143800001591444,0.99010699987411499,-0.38103199005126953},
    {67,-0.065236002206802368,-2.579416036605835,0.24753600358963013},
    {68,-0.042272001504898071,1.4411840438842773,-0.29508298635482788},
    {69,0.0019219999667257071,-0.4960860013961792,0.63173598051071167},
    {70,-0.12921799719333649,-2.3314270973205566,0.054496999830007553},
    {71,0.022931000217795372,-0.84447097778320312,0.38738098740577698},
    {72,-0.034120000898838043,-1.4431500434875488,0.098422996699810028},
    {73,0.026223000138998032,0.18223099410533905,-1.2586519718170166},
    {74,0.022236999124288559,0.069807998836040497,-2.3820950984954834},
    {75,-0.005824000108987093,0.39332500100135803,-0.27542799711227417},
    {76,0.043653000146150589,0.14832699298858643,-1.1368780136108398},
    {77,0.057266999036073685,0.24628099799156189,-1.2687400579452515},
    {78,0.002340999897569418,-0.75448900461196899,0.27163800597190857},
    {79,0.012996000237762928,-0.3639490008354187,0.70959198474884033},
    {80,-0.026517000049352646,-2.3221859931945801,0.035744000226259232},
    {81,-0.0058400002308189869,0.42194300889968872,-0.048184998333454132},
    {82,-0.016568999737501144,1.1099940538406372,-0.34849700331687927},
    {83,-0.068157002329826355,-3.3269989490509033,0.21299000084400177},
    {84,0.039974000304937363,-1.2173449993133545,1.082671046257019},
    {85,0.18819500505924225,-0.48289400339126587,1.4045250415802002},
    {86,0.078027002513408661,-1.0782150030136108,0.74040299654006958},
    {87,0.00011899999663000926,-1.2019979953765869,0.37749201059341431},
    {88,0.085056997835636139,-0.43939098715782166,1.2647340297698975},
    {89,0.0089720003306865692,-0.18440499901771545,0.4572640061378479},
    {90,0.0088120000436902046,0.30396699905395508,-0.95991098880767822},
    {91,-0.023507999256253242,1.2487529516220093,0.046227999031543732},
    {92,0.0070039997808635235,-0.59442102909088135,0.53963297605514526},
    {93,0.033851999789476395,0.28496098518371582,-1.4895249605178833},
    {94,-0.0032530000898987055,0.48120799660682678,-0.52712398767471313},
    {95,0.029097000136971474,0.26743900775909424,-1.6007850170135498},
    {96,-0.0084790000692009926,-1.310763955116272,0.15243099629878998},
    {97,-0.01079500000923872,0.45613598823547363,-0.72050899267196655},
    {98,-0.024620000272989273,-1.7320619821548462,0.068363003432750702},
    {99,0.0037380000576376915,-0.19303299486637115,0.68243497610092163},
    {100,-0.012264000251889229,-1.6095290184020996,0.075268000364303589},
    {101,-0.0048670000396668911,0.74286502599716187,-0.21510200202465057},
    {102,0.076725997030735016,-0.2683509886264801,1.3094140291213989},
    {103,0.028578000143170357,-0.058793000876903534,1.2196329832077026},
    {104,0.019694000482559204,-0.35142898559570312,0.84926998615264893},
    {105,-0.029093999415636063,-1.0507299900054932,0.2980630099773407},
    {106,-0.029144000262022018,0.82547801733016968,-0.32687199115753174},
    {107,0.019741000607609749,0.20452600717544556,-0.83760201930999756},
    {108,0.0043299999088048935,0.20577900111675262,-0.66829800605773926},
    {109,-0.035500999540090561,-1.2969900369644165,0.13897499442100525},
    {110,-0.016172999516129494,-1.3110569715499878,0.075751997530460358},
    {111,-0.022151000797748566,-1.0524389743804932,0.19241100549697876},
    {112,-0.022707000374794006,-1.3735309839248657,0.066780999302864075},
    {113,0.016607999801635742,-0.037135999649763107,0.77846401929855347},
    {114,-0.013309000059962273,-0.99850702285766602,0.12248100340366364},
    {115,-0.033732000738382339,1.4461359977722168,0.013151999562978745},
    {116,0.016935000196099281,-0.37121298909187317,0.52842199802398682},
    {117,0.0033259999472647905,-0.57568502426147461,0.39261901378631592},
    {118,0.083644002676010132,0.016116000711917877,-2.1173279285430908},
    {119,0.2578519880771637,-0.081609003245830536,0.98782497644424438},
    {120,-0.036566998809576035,-1.1512110233306885,0.096459001302719116},
    {121,-0.016445999965071678,0.37315499782562256,-0.14585399627685547},
    {122,-0.003751999931409955,0.26179298758506775,-0.58156698942184448},
    {123,-0.0063660000450909138,0.75477397441864014,-0.17055200040340424},
    {124,-0.0038499999791383743,0.22653999924659729,-0.63876402378082275},
    {125,-0.045494001358747482,-1.2640299797058105,0.25260698795318604},
    {126,-0.023941000923514366,0.87068402767181396,-0.27104699611663818},
    {127,-0.0775580033659935,-1.3901610374450684,0.23612299561500549},
    {128,0.023614000529050827,0.066140003502368927,-1.2645419836044312},
    {129,-0.002575000049546361,-0.53841698169708252,0.30379098653793335},
    {130,0.12010800093412399,-0.35343000292778015,0.52866202592849731},
    {131,0.0022899999748915434,-0.58701997995376587,0.24061000347137451},
    {132,0.069716997444629669,-0.33348900079727173,0.51916301250457764},
    {133,-0.046670001000165939,0.69795399904251099,-0.014895999804139137},
    {134,-0.050129000097513199,0.86146199703216553,-0.25986000895500183},
    {135,0.03014799952507019,0.19332799315452576,-0.59131097793579102},
    {136,0.091085001826286316,-0.89233100414276123,1.043423056602478},
    {137,0.012818999588489532,-1.2597670555114746,0.55317097902297974},
    {138,0.015931999310851097,-0.86254400014877319,0.63731801509857178},
    {139,0.0022780001163482666,-0.74639201164245605,0.53155601024627686},
    {140,0.03184099867939949,-1.2650489807128906,0.36153900623321533},
    {141,0.0026960000395774841,-0.98290401697158813,0.36013001203536987},
    {142,-0.01205500029027462,0.64068400859832764,-0.50125002861022949},
    {143,0.021324999630451202,-0.24034999310970306,0.85448002815246582},
    {144,0.030486000701785088,-0.34273600578308105,1.1428849697113037},
    {145,-0.045079998672008514,1.097694993019104,-0.17974600195884705},
    {146,-0.071700997650623322,1.5735000371932983,-0.31433498859405518},
    {147,0.059218000620603561,-0.27582401037216187,1.0448570251464844},
    {148,0.0067010000348091125,-1.0974019765853882,0.19801199436187744},
    {149,0.041046999394893646,0.30547699332237244,-1.3287999629974365},
    {150,-0.00085499999113380909,0.25807100534439087,-0.70052897930145264},
    {151,-0.03036000020802021,-1.2306419610977173,0.22609399259090424},
    {152,-0.012930000200867653,0.40758600831031799,-0.51234501600265503},
    {153,0.03736799955368042,-0.094755001366138458,0.61765098571777344},
    {154,0.024434000253677368,-0.41100600361824036,0.47630500793457031},
    {155,0.05700799822807312,0.2524929940700531,-0.68669801950454712},
    {156,-0.016313999891281128,-0.93928402662277222,0.11448100209236145},
    {157,-0.17648899555206299,1.245108962059021,-0.056519001722335815},
    {158,0.176146000623703,-0.32528200745582581,0.8279150128364563},
    {159,-0.0073910001665353775,0.34783700108528137,-0.17929099500179291},
    {160,0.060890998691320419,0.055098000913858414,-1.5480779409408569},
    {161,-0.029123000800609589,-1.0255639553070068,0.2410690039396286},
    {162,-0.045648999512195587,1.0301599502563477,-0.31672099232673645},
    {163,0.03733300045132637,0.21620599925518036,-0.82589900493621826},
    {164,-0.024411000311374664,-1.5957959890365601,0.051139000803232193},
    {165,-0.059806998819112778,-1.0312290191650391,0.13092300295829773},
    {166,-0.030106000602245331,-1.4781630039215088,0.037211999297142029},
    {167,0.0074209999293088913,-0.24024100601673126,0.49333998560905457},
    {168,-0.0021909999195486307,0.28941500186920166,-0.57259601354598999},
    {169,0.020860999822616577,-0.23148399591445923,0.63765901327133179},
    {170,-0.0066990000195801258,-1.2107750177383423,0.064018003642559052},
    {171,0.018758000805974007,0.24461300671100616,-0.99786698818206787},
    {172,-0.044323001056909561,-1.3699189424514771,0.036051999777555466},
    {173,0.022859999909996986,0.21288399398326874,-1.039762020111084},
    {174,-0.00098600005730986595,0.3244360089302063,-0.54291802644729614},
    {175,0.017239000648260117,-0.28323900699615479,0.44468200206756592},
    {176,-0.034531001001596451,-2.3107020854949951,-0.0031399999279528856},
    {177,0.067006997764110565,0.28715699911117554,-0.6448100209236145},
    {178,0.2377689927816391,-0.27174800634384155,0.80219101905822754},
    {179,-0.012903000228106976,-1.5317620038986206,0.21423600614070892},
    {180,0.010514999739825726,0.077037997543811798,-1.0581140518188477},
    {181,0.016969000920653343,0.14306700229644775,-0.85828399658203125},
    {182,-0.0072460002265870571,-1.1020129919052124,0.064906999468803406},
    {183,0.01055699959397316,0.013964000158011913,0.63601499795913696},
    {184,0.0061380001716315746,-0.34545901417732239,0.56296801567077637},
    {185,0.013158000074326992,0.1992730051279068,-1.5040320158004761},
    {186,0.003131000092253089,-0.40903699398040771,0.37796398997306824},
    {187,-0.10920699685811996,-2.222707986831665,0.12178199738264084},
    {188,0.0081820003688335419,-0.28652000427246094,0.67890799045562744},
    {189,0.031346999108791351,-0.88884598016738892,0.94936800003051758},
    {190,0.031918000429868698,-1.1146880388259888,0.48888999223709106},
    {191,0.0065939999185502529,-1.0097689628601074,0.49723801016807556},
    {192,0.026148000732064247,0.25991299748420715,-1.2537480592727661},
    {193,0.012845000252127647,-0.57138597965240479,0.59659498929977417},
    {194,0.026344999670982361,-0.5520319938659668,0.30217400193214417},
    {195,-0.015083000063896179,-1.2871240377426147,0.22354200482368469},
    {196,-0.038887001574039459,1.7425049543380737,-0.099747002124786377},
    {197,-0.0057029998861253262,-1.0523240566253662,0.18362599611282349},
    {198,-0.0014860000228509307,0.56784200668334961,-0.46742001175880432},
    {199,-0.028486000373959541,1.308290958404541,-0.26460900902748108},
    {200,0.066224999725818634,-0.46210700273513794,0.41749599575996399},
    {201,0.0088569996878504753,-0.41474899649620056,0.59204798936843872},
    {202,0.011355999857187271,0.36103099584579468,-0.45781201124191284},
    {203,-0.0027679998893290758,-0.89238899946212769,0.14199000597000122},
    {204,0.011246999725699425,0.29353401064872742,-0.97330600023269653},
    {205,0.0071970000863075256,-0.79334902763366699,0.18313400447368622},
    {206,0.031768999993801117,0.15523099899291992,-1.3245639801025391},
    {207,0.02517399936914444,0.03421499952673912,-2.0948131084442139},
    {208,0.0075360001064836979,-0.39450600743293762,0.51333999633789062},
    {209,0.032873000949621201,0.088372997939586639,-1.2814120054244995},
    {210,-0.0027379998937249184,0.55286502838134766,-0.4638499915599823},
    {211,-0.038075000047683716,-1.8497270345687866,0.045944001525640488},
    {212,-0.038984000682830811,-0.48223701119422913,0.34760600328445435},
    {213,0.0028029999230057001,-0.45154699683189392,0.42806300520896912},
    {214,-0.054145999252796173,-0.84520798921585083,0.16674900054931641},
    {215,-0.008328000083565712,0.35348299145698547,-0.47163200378417969},
    {216,0.033778000622987747,0.18463100492954254,-1.6686669588088989},
    {217,-0.11238099634647369,-1.2521569728851318,0.035992000252008438},
    {218,-0.010408000089228153,-0.8162040114402771,0.23428599536418915},
    {219,-0.0049439999274909496,-0.92584699392318726,0.10034800320863724},
    {220,-0.0093029998242855072,0.56499302387237549,-0.18881900608539581},
    {221,-0.011749999597668648,0.80302399396896362,-0.38277000188827515},
    {222,-0.023217000067234039,-0.84926998615264893,0.19671200215816498},
    {223,0.01686600036919117,-0.40591898560523987,0.50695300102233887},
    {224,-0.024031000211834908,-1.5297520160675049,0.23344999551773071},
    {225,-0.036945998668670654,0.63007700443267822,-0.3178040087223053},
    {226,-0.061563998460769653,0.58627897500991821,-0.012107999995350838},
    {227,0.021661000326275826,-0.25623700022697449,1.0409849882125854},
    {228,-0.003671000013127923,0.29171100258827209,-0.83287298679351807},
    {229,0.044849000871181488,-0.39633199572563171,0.45662000775337219},
    {230,0.057195000350475311,0.2102389931678772,-1.500480055809021},
    {231,-0.011342000216245651,0.44071298837661743,-0.38653799891471863},
    {232,-0.012004000134766102,0.93954598903656006,-0.10589499771595001},
    {233,0.022515999153256416,0.0094480002298951149,-1.6799509525299072},
    {234,-0.019809000194072723,-1.0133639574050903,0.24146600067615509},
    {235,0.015891000628471375,-0.37507599592208862,0.4661409854888916},
    {236,-0.0091420002281665802,-0.80484098196029663,0.17816999554634094},
    {237,-0.0044740000739693642,-1.0562069416046143,0.073305003345012665},
    {238,0.12742500007152557,0.20165599882602692,-1.5467929840087891},
    {239,0.047703001648187637,-0.37937799096107483,0.3788599967956543},
    {240,0.0536080002784729,0.21220499277114868,-1.2399710416793823},
    {241,-0.039680998772382736,-1.0257550477981567,0.05128299817442894},
    {242,-0.067327000200748444,-1.0304750204086304,0.23005299270153046},
    {243,0.13337600231170654,-0.20869000256061554,1.2272510528564453},
    {244,-0.20919300615787506,0.87929898500442505,-0.044254999607801437},
    {245,-0.065589003264904022,1.0443429946899414,-0.21682099997997284},
    {246,0.061882998794317245,0.13798199594020844,-1.900905966758728},
    {247,-0.025578999891877174,-1.6607600450515747,0.0058439997956156731},
    {248,-0.034827001392841339,0.79940402507781982,-0.082406997680664062},
    {249,-0.018209999427199364,-0.96073997020721436,0.06632000207901001},
    {250,0.015070999972522259,0.1989939957857132,-0.76433002948760986},
    {251,0.046324998140335083,-1.0362670421600342,0.82201498746871948},
    {252,0.015406999737024307,-1.2327589988708496,0.29647698998451233},
    {253,0.012808999978005886,-0.75852298736572266,0.57985502481460571},
    {254,0.049150999635457993,-0.38983899354934692,0.89680302143096924},
    {255,0.012621000409126282,-0.71799302101135254,0.50440901517868042},
    {256,-0.018768999725580215,0.55147600173950195,-0.70555400848388672},
    {257,0.041965000331401825,-0.4478209912776947,0.70985502004623413},
    {258,-0.051401998847723007,-1.0932120084762573,0.26701900362968445},
    {259,-0.07096099853515625,0.83618402481079102,-0.38318100571632385},
    {260,0.016745999455451965,-0.25733101367950439,0.25966501235961914},
    {261,-0.0062400000169873238,0.31631499528884888,-0.58796900510787964},
    {262,-0.03939799964427948,-1.0491210222244263,0.16822400689125061},
    {263,0,0.16144199669361115,-0.87876898050308228},
    {264,-0.022307999432086945,-0.69053500890731812,0.23607000708580017},
    {265,0.0018919999711215496,0.24989199638366699,-0.56583297252655029},
    {266,0.0010730000212788582,-0.50415802001953125,0.38374501466751099},
    {267,0.039230998605489731,0.042619001120328903,-1.3875889778137207},
    {268,0.062238000333309174,0.14119400084018707,-1.0688860416412354},
    {269,0.0021399999968707561,-0.89622402191162109,0.19796399772167206},
    {270,0.0009180000051856041,-0.45337298512458801,0.43532699346542358},
    {271,-0.0069169998168945312,0.33822798728942871,-0.44793000817298889},
    {272,-0.023866999894380569,-0.7890859842300415,0.2251179963350296},
    {273,-0.10262800008058548,-2.2831439971923828,-0.0053960001096129417},
    {274,-0.0095239998772740364,0.3934670090675354,-0.52242201566696167},
    {275,0.039877001196146011,0.032799001783132553,-1.5079489946365356},
    {276,-0.013144999742507935,-1.0839990377426147,0.18482400476932526},
    {277,-0.05059099942445755,-1.8822289705276489,-0.0022199999075382948},
    {278,0.024917000904679298,0.14593400061130524,-2.2196519374847412},
    {279,-0.0076370001770555973,-1.0164569616317749,0.058797001838684082},
    {280,0.042911998927593231,0.15443000197410583,-1.1843889951705933},
    {281,0.00023000000510364771,-0.77305799722671509,0.12189900130033493},
    {282,0.0090929996222257614,-0.11450099945068359,0.71091300249099731},
    {283,0.011145000346004963,0.070000998675823212,-1.0534820556640625},
    {284,-0.052453000098466873,-1.7594360113143921,0.19523799419403076},
    {285,-0.23020699620246887,0.95840299129486084,-0.25045698881149292},
    {286,-0.016365999355912209,0.46731901168823242,-0.21108399331569672},
    {287,-0.017208000645041466,0.70835697650909424,-0.28018298745155334},
    {288,-0.03664800152182579,-1.1013339757919312,0.24341100454330444},
    {289,-0.01030499953776598,-1.0933129787445068,0.056258998811244965},
    {290,-0.01371300034224987,-0.26438099145889282,0.19821000099182129},
    {291,0.029308000579476357,-0.22142399847507477,1.0525950193405151},
    {292,0.024077000096440315,0.18485699594020844,-1.7203969955444336},
    {293,0.0061280000954866409,-0.92721498012542725,0.05875299870967865},
    {294,-0.022377999499440193,1.9646559953689575,0.027785999700427055},
    {295,-0.0070440000854432583,0.21427600085735321,-0.48407599329948425},
    {296,-0.040603000670671463,-1.175434947013855,0.16061200201511383},
    {297,-0.024466000497341156,-1.1239900588989258,0.041110001504421234},
    {298,0.0025309999473392963,-0.17169700562953949,0.32178801298141479},
    {299,-0.019588999450206757,0.82720202207565308,-0.26376700401306152},
    {300,-0.029635999351739883,-1.1524770259857178,0.14999300241470337},
    {301,-0.015030000358819962,-1.0491830110549927,0.040160998702049255},
    {302,-0.060715001076459885,-1.0903840065002441,0.15330800414085388},
    {303,-0.012790000066161156,0.42248600721359253,-0.42399200797080994},
    {304,-0.020247999578714371,-0.91866999864578247,0.18485699594020844},
    {305,-0.030683999881148338,-1.5958670377731323,0.0025760000571608543},
    {306,-0.020718000829219818,-0.66299998760223389,0.310371994972229},
    {307,-0.0017290000105276704,0.19183400273323059,-0.65084999799728394},
    {308,-0.031394001096487045,-0.63643002510070801,0.15408399701118469},
    {309,0.019003000110387802,-0.18919399380683899,1.5294510126113892},
    {310,0.0061769997701048851,-0.10597900301218033,0.64859598875045776},
    {311,-0.01016599964350462,-1.0802700519561768,0.037176001816987991},
    {312,-0.0014169999631121755,0.34157499670982361,-0.097737997770309448},
    {313,-0.0040799998678267002,0.47624599933624268,-0.34366300702095032},
    {314,-0.044096998870372772,0.97634297609329224,-0.019173000007867813},
    {315,-0.060669999569654465,-2.1752851009368896,-0.028925999999046326},
    {316,-0.032931998372077942,-0.64383101463317871,0.16494099795818329},
    {317,-0.14722800254821777,-1.4745830297470093,0.0025839998852461576},
    {318,-0.01193000003695488,0.4244140088558197,-0.17712600529193878},
    {319,0.14517900347709656,0.02544499933719635,-1.277940034866333},
    {320,0.051447998732328415,0.15678399801254272,-1.5188430547714233},
    {321,0.0031479999888688326,-0.40424400568008423,0.32429701089859009},
    {322,-0.043600000441074371,-1.9932260513305664,0.15018600225448608},
    {323,0.12899599969387054,-0.62161999940872192,1.1116520166397095},
    {324,-0.091261997818946838,1.0143059492111206,-0.61335200071334839},
    {325,0.014271999709308147,-1.0261659622192383,0.39779999852180481},
    {326,0.032889999449253082,-1.1386079788208008,0.28690800070762634},
    {327,0.012590000405907631,-0.56645601987838745,0.45172399282455444},
    {328,0.014661000110208988,0.3050599992275238,-0.68129599094390869},
    {329,-0.033555999398231506,-1.7208939790725708,0.061439000070095062},
    {330,0.14252699911594391,0.23192200064659119,-1.7297149896621704},
    {331,-0.0062079997733235359,-1.2163300514221191,0.12160199880599976},
    {332,0.018178999423980713,0.32553699612617493,-0.81003999710083008},
    {333,0.025036999955773354,-0.31698799133300781,0.6736140251159668},
    {334,0.046560999006032944,-0.11089800298213959,0.84082502126693726},
    {335,-0.008999999612569809,0.39574500918388367,-0.47624599933624268},
    {336,0.04080599918961525,-0.00018000000272877514,0.94570702314376831},
    {337,-0.03422199934720993,0.75206297636032104,-0.31531500816345215},
    {338,-0.039716001600027084,-0.83139598369598389,0.17744399607181549},
    {339,0.0025170000735670328,-0.59377998113632202,0.24657000601291656},
    {340,0.027428999543190002,0.15998399257659912,-0.42781999707221985},
    {341,0.034986000508069992,0.035055998712778091,-1.5988600254058838},
    {342,0.004497000016272068,-0.52034300565719604,0.37828299403190613},
    {343,0.0027699999045580626,-0.53182601928710938,0.24951000511646271},
    {344,0.035174001008272171,0.19983400404453278,-1.444612979888916},
    {345,0.025970999151468277,0.044426999986171722,-1.3622980117797852},
    {346,-0.015783999115228653,-0.91020399332046509,0.27190300822257996},
    {347,-0.0075880000367760658,0.092064999043941498,-0.81628900766372681},
    {348,0.020754000172019005,0.21185700595378876,-0.74729001522064209},
    {349,0.059829000383615494,-0.27301099896430969,0.80923300981521606},
    {350,0.039039000868797302,-0.10432299971580505,0.86226201057434082},
    {351,0.021665999665856361,0.062709003686904907,-0.98894298076629639},
    {352,-0.027496999129652977,-0.92690998315811157,0.15586300194263458},
    {353,0.010462000034749508,0.13418099284172058,-0.70386397838592529},
    {354,0.024870999157428741,0.1970670074224472,-0.40263301134109497},
    {355,-0.016036000102758408,-1.140982985496521,0.073997996747493744},
    {356,0.04862700030207634,0.16990399360656738,-0.72152197360992432},
    {357,0.0012619999470189214,-0.47389799356460571,0.2625499963760376},
    {358,-0.08803500235080719,-2.1606519222259521,0.14554800093173981},
    {359,0.018356999382376671,0.04475099965929985,-1.0766370296478271},
    {360,0.03527500107884407,-0.032919000834226608,1.2153890132904053},
    {361,-0.20392900705337524,-1.3187999725341797,0.015503999777138233},
    {362,-0.0166190005838871,0.36850199103355408,-0.15283699333667755},
    {363,0.037739001214504242,-0.25727799534797668,0.70655298233032227},
    {364,0.0022720000706613064,-0.077602997422218323,0.33367800712585449},
    {365,-0.014802999794483185,-0.78524798154830933,0.076934002339839935},
    {366,-0.048319000750780106,1.7022320032119751,0.049722000956535339},
    {367,-0.029539000242948532,0.7767069935798645,-0.24534299969673157},
    {368,-0.04616900160908699,-1.492277979850769,0.1234000027179718},
    {369,-0.028064999729394913,-2.1345369815826416,-0.025797000154852867},
    {370,-0.005733999889343977,0.56982600688934326,-0.12056600302457809},
    {371,-0.010111000388860703,0.67911398410797119,-0.26638001203536987},
    {372,0.011359999887645245,0.24789799749851227,-0.64493000507354736},
    {373,0.051809001713991165,0.01471600029617548,-1.2395579814910889},
    {374,0.033291999250650406,-0.0082559995353221893,1.0168470144271851},
    {375,-0.014494000002741814,0.45066800713539124,-0.36250999569892883},
    {376,-0.03422199934720993,-0.95292502641677856,0.20684599876403809},
    {377,-0.080654002726078033,-2.0139501094818115,-0.023084999993443489},
    {378,-0.00089399999706074595,0.39572000503540039,-0.29351300001144409},
    {379,0.097162000834941864,-0.24980300664901733,1.0859220027923584},
    {380,0.036614000797271729,-0.057844001799821854,1.216215968132019},
    {381,0.051693998277187347,0.043062999844551086,-1.0636160373687744},
    {382,-0.024557000026106834,-0.48946800827980042,0.17182900011539459},
    {383,0.32736799120903015,-0.29688599705696106,0.51798301935195923},
    {384,0.0076959999278187752,-0.59805899858474731,0.24803200364112854},
    {385,0.16172200441360474,-0.029613999649882317,-2.3162529468536377},
    {386,-0.0047889999113976955,0.37457901239395142,-0.32779198884963989},
    {387,-0.018402999266982079,-0.99692702293395996,0.072948001325130463},
    {388,0.077665001153945923,0.14175699651241302,-1.7238730192184448},
    {389,0.018921000882983208,-0.2127310037612915,1.0165189504623413},
    {390,-0.079397998750209808,-1.3164349794387817,0.1498199999332428},
    {391,-0.0680370032787323,0.49421998858451843,-0.29091000556945801},
    {392,-0.0061010001227259636,0.42430499196052551,-0.33899301290512085},
    {393,0.031927000731229782,-0.031046999618411064,-2.3459999561309814},
    {394,-0.029843999072909355,-0.78989601135253906,0.1541769951581955},
    {395,-0.080541998147964478,-2.2509229183197021,-0.030906999483704567},
    {396,0.0038109999150037766,-0.25577300786972046,0.23785500228404999},
    {397,0.033647000789642334,-0.22541399300098419,0.92307400703430176},
    {398,0.0082809999585151672,-0.28896200656890869,0.31046199798583984},
    {399,0.10104399919509888,-0.034864000976085663,-2.7102620601654053},
    {400,-0.010009000077843666,0.59715402126312256,-0.033831000328063965},
    {401,0.0071919998154044151,-0.47738000750541687,0.22686000168323517},
    {402,0.024969000369310379,0.22877700626850128,-1.0435529947280884},
    {403,0.27908000349998474,-0.25818100571632385,0.76780498027801514},
    {404,-0.044213000684976578,-0.59798002243041992,0.28039899468421936},
    {405,-0.014136999845504761,0.7098730206489563,-0.25645199418067932},
    {406,0.13771200180053711,-0.55870598554611206,1.0953769683837891},
    {407,0.034460999071598053,-0.71171897649765015,0.52899599075317383},
    {408,0.018580000847578049,-1.1157519817352295,0.40593999624252319},
    {409,0.025041999295353889,-0.40892499685287476,0.74129998683929443},
    {410,0.057179000228643417,-0.38054299354553223,0.73647701740264893},
    {411,0.014932000078260899,-0.69945502281188965,0.37950998544692993},
    {412,0.0088900001719594002,-0.5455859899520874,0.36332499980926514},
    {413,0.030435999855399132,-0.10124599933624268,0.79585897922515869},
    {414,-0.04416000097990036,0.84410899877548218,-0.32976400852203369},
    {415,0.018461000174283981,0.26326599717140198,-0.96736502647399902},
    {416,0.010614999569952488,0.15251900255680084,-1.058987021446228},
    {417,-0.045974001288414001,-1.9918340444564819,0.13629099726676941},
    {418,0.082900002598762512,-0.32037198543548584,0.60304200649261475},
    {419,-0.008913000114262104,0.59586602449417114,-0.2113959938287735},
    {420,0.042814001441001892,0.022925000637769699,-1.4679330587387085},
    {421,-0.0087139997631311417,-0.43989500403404236,0.20439699292182922},
    {422,-0.0043390002101659775,-0.89066797494888306,0.1046999990940094},
    {423,0.0080749997869133949,0.21164199709892273,-0.40231600403785706},
    {424,0.096739001572132111,0.013319999910891056,-1.6085360050201416},
    {425,-0.030536999925971031,1.0063740015029907,-0.1341329962015152},
    {426,-0.06085599958896637,-1.4689979553222656,0.009424000047147274},
    {427,-0.038162000477313995,-0.81636399030685425,0.26171201467514038},
    {428,-0.0096960002556443214,0.11561699956655502,-0.71693199872970581},
    {429,0.048902999609708786,0.13050499558448792,-1.6448370218276978},
    {430,-0.041611999273300171,-1.1795840263366699,0.025017000734806061},
    {431,-0.020188000053167343,0.63188201189041138,-0.10490400344133377},
    {432,-0.00097900000400841236,0.18507799506187439,-0.53565901517868042},
    {433,-0.033622000366449356,-0.93127602338790894,0.20071500539779663},
    {434,0.019455999135971069,0.038029000163078308,-1.0112210512161255},
    {435,-0.00031800000579096377,0.36457699537277222,-0.2761090099811554},
    {436,-0.00038899999344721437,0.19665899872779846,-0.53410500288009644},
    {437,-0.09349600225687027,-1.6772350072860718,0.20727099478244781},
    {438,-0.077877998352050781,-3.0760629177093506,-0.035803999751806259},
    {439,0.016947999596595764,0.21447399258613586,-0.71376299858093262},
    {440,-0.021459000185132027,-1.146806001663208,0.015855999663472176},
    {441,-0.012865999713540077,0.83812397718429565,-0.065944001078605652},
    {442,0.0078220004215836525,-0.28026801347732544,0.79376900196075439},
    {443,0.10294400155544281,0.17832300066947937,-0.68412202596664429},
    {444,-0.037487998604774475,0.96189999580383301,-0.21735599637031555},
    {445,0.025505999103188515,0.010103999637067318,1.2461110353469849},
    {446,0.00066700001480057836,-0.53488200902938843,0.14746299386024475},
    {447,-0.28867900371551514,0.82172799110412598,-0.014948000200092793},
    {448,0.091294996440410614,-0.19605399668216705,1.0803170204162598},
    {449,0.12056600302457809,-0.023848999291658401,1.13926100730896},
    {450,-0.073775000870227814,-1.3583840131759644,-0.0042039998807013035},
    {451,-0.033128000795841217,-0.64483201503753662,0.24142199754714966},
    {452,-0.043937001377344131,0.84285402297973633,-0.20624800026416779},
    {453,0.18110199272632599,0.1921209990978241,-1.2222139835357666},
    {454,-0.011850999668240547,-0.72677397727966309,0.052687998861074448},
    {455,0.0045920000411570072,-0.36305201053619385,0.29223799705505371},
    {456,0.0070620002225041389,0.058116000145673752,-0.67161601781845093},
    {457,-0.023715000599622726,0.4714210033416748,0.018580000847578049},
    {458,-0.06717199832201004,-1.1331889629364014,0.023780999705195427},
    {459,-0.065310001373291016,0.98253500461578369,0.028362000361084938},
    {460,0.022791000083088875,-0.28213700652122498,0.58993399143218994},
    {461,-0.019037999212741852,-0.6371150016784668,0.26514598727226257},
    {462,-0.0068689999170601368,0.37487301230430603,-0.33232098817825317},
    {463,-0.040146000683307648,-1.304872989654541,0.15724299848079681},
    {464,-0.040530998259782791,-2.0458049774169922,-0.026925999671220779},
    {465,-0.012253999710083008,0.77649402618408203,-0.042971000075340271},
    {466,-0.027219999581575394,0.17424400150775909,-0.44600901007652283},
    {467,-0.088366001844406128,-1.5036419630050659,0.14289900660514832},
    {468,-0.0079159997403621674,0.28666698932647705,-0.37923699617385864},
    {469,-0.041960000991821289,1.3846950531005859,0.065026998519897461},
    {470,0.045662999153137207,-0.22452299296855927,0.79521000385284424},
    {471,-0.14090600609779358,-1.5879319906234741,0.11359000205993652},
    {472,-0.059216000139713287,-1.1945960521697998,-0.0071640000678598881},
    {473,0.0043390002101659775,-0.1552869975566864,0.40664499998092651},
    {474,-0.00203699991106987,0.25927901268005371,-0.38368299603462219},
    {475,0.27516499161720276,-0.08849799633026123,0.76787501573562622},
    {476,-0.026601999998092651,0.75024497509002686,-0.22621999680995941},
    {477,0.040906000882387161,0.12158600240945816,-1.4566910266876221},
    {478,0.0055320002138614655,-0.36611500382423401,0.25968599319458008},
    {479,0.0318790003657341,-0.075019001960754395,0.48484799265861511},
    {480,-0.041482001543045044,0.78220397233963013,-0.21992200613021851},
    {481,-0.096130996942520142,-0.89456301927566528,0.146807000041008},
    {482,-0.011568999849259853,0.82714098691940308,-0.20275600254535675},
    {483,0.018312999978661537,0.016367999836802483,0.27306801080703735},
    {484,-0.034166000783443451,1.1307320594787598,-0.18810899555683136},
    {485,-0.024476999416947365,-0.57791298627853394,0.15812499821186066},
    {486,0.04895700141787529,-0.022564999759197235,-1.637328028678894},
    {487,-0.020702999085187912,-0.54512101411819458,0.24086999893188477},
    {488,-0.023002000525593758,-1.22365403175354,-0.0073440000414848328},
    {489,0.064585000276565552,0.14695599675178528,-0.44967499375343323},
    {490,0.012666000053286552,-0.27873900532722473,0.4387660026550293},
    {491,-0.012002999894320965,-0.24289099872112274,0.25350099802017212},
    {492,-0.026443999260663986,-0.85864800214767456,0.026025999337434769},
    {493,-0.025547999888658524,0.69287902116775513,-0.0021160000469535589},
    {494,0.039115000516176224,-0.16589100658893585,1.5209139585494995},
    {495,-0.0060330000706017017,0.43856900930404663,-0.21613700687885284},
    {496,-0.0339369997382164,-0.97998398542404175,0.022133000195026398},
    {497,0.040672998875379562,-0.90474700927734375,0.64410597085952759},
    {498,0.025609999895095825,-0.79216998815536499,0.57489997148513794},
    {499,0.19959500432014465,-0.30099600553512573,1.3143850564956665},
    {500,0.012404999695718288,-0.89882999658584595,0.29205799102783203},
    {501,0.039207998663187027,-0.41955199837684631,0.53463298082351685},
    {502,-0.030843999236822128,0.45793399214744568,-0.4462909996509552},
    {503,-0.035523001104593277,0.91310501098632812,-0.27373200654983521},
    {504,-0.061650000512599945,-1.4697799682617188,0.20364099740982056},
    {505,-0.011739999987185001,-1.0482879877090454,0.067801997065544128},
    {506,0.066933996975421906,0.29274499416351318,-0.52282899618148804},
    {507,-0.020631000399589539,-1.2855139970779419,0.044550999999046326},
    {508,-0.022357000038027763,-0.85753798484802246,0.18434000015258789},
    {509,0.0011500000255182385,0.16405500471591949,-0.6912500262260437},
    {510,0.035872999578714371,0.15756499767303467,-0.84262597560882568},
    {511,0.030659999698400497,0.021637000143527985,-1.3634690046310425},
    {512,0.005555999930948019,-0.16737000644207001,0.2588840126991272},
    {513,-0.0061160000041127205,-0.9727180004119873,0.066100001335144043},
    {514,-0.030316999182105064,0.98474198579788208,-0.016448000445961952},
    {515,-0.0097200004383921623,0.47604700922966003,-0.32516700029373169},
    {516,-0.057126998901367188,-0.95920699834823608,0.19938200712203979},
    {517,0.0040059997700154781,-0.52612501382827759,0.2242870032787323},
    {518,0.033734001219272614,0.17070099711418152,-1.0737580060958862},
    {519,-0.034641999751329422,-1.1343129873275757,0.036540001630783081},
    {520,0.046923000365495682,0.25832301378250122,-0.71535801887512207},
    {521,-0.0087660001590847969,0.19640900194644928,-0.53355097770690918},
    {522,0.065627999603748322,-0.051194999366998672,0.97610700130462646},
    {523,-0.044165000319480896,1.0631920099258423,-0.23462599515914917},
    {524,0.017304999753832817,-0.18582899868488312,0.45889899134635925},
    {525,0.033135998994112015,-0.029381999745965004,-2.665132999420166},
    {526,-0.021029999479651451,0.99979901313781738,0.024937000125646591},
    {527,0.029783999547362328,-0.02960599958896637,-2.1695868968963623},
    {528,0.055291999131441116,-0.00075599999399855733,0.74651998281478882},
    {529,-0.033597998321056366,-1.5274159908294678,0.011060000397264957},
    {530,0.019602999091148376,0.033574998378753662,0.9952620267868042},
    {531,-0.02078700065612793,0.7661290168762207,-0.24670800566673279},
    {532,0.03253600001335144,0.16263400018215179,-0.61134302616119385},
    {533,-0.01078800018876791,-0.97839701175689697,0.028969999402761459},
    {534,-0.0099560003727674484,0.4614579975605011,-0.13510499894618988},
    {535,-0.0037489999085664749,0.2545819878578186,-0.51955598592758179},
    {536,-0.041779998689889908,-0.80565100908279419,0.15208500623703003},
    {537,-0.034221000969409943,-1.3137799501419067,-0.0035800000187009573},
    {538,0.010130000300705433,0.2017579972743988,-0.61339598894119263},
    {539,-0.089849002659320831,0.97632801532745361,-0.20884799957275391},
    {540,0.026097999885678291,-0.18807999789714813,0.47705799341201782},
    {541,-0.0037539999466389418,-0.67980402708053589,0.11288800090551376},
    {542,0.03197300061583519,0.18951700627803802,-1.4967479705810547},
    {543,0.019332999363541603,-0.2360990047454834,0.81320500373840332},
    {544,0.0019490000559017062,0.24830399453639984,-0.069211997091770172},
    {545,-0.044146999716758728,-1.0418920516967773,0.048053000122308731},
    {546,-0.044681999832391739,0.51346302032470703,-0.0073799998499453068},
    {547,-0.10757499933242798,1.6202019453048706,-0.18667599558830261},
    {548,-0.12846800684928894,2.9869480133056641,0.095427997410297394},
    {549,-0.04475799947977066,0.60405302047729492,-0.27058699727058411},
    {550,-0.043990999460220337,-0.61790502071380615,0.15997199714183807},
    {551,-0.12268999963998795,0.66327202320098877,-0.23636999726295471},
    {552,-0.019982999190688133,-1.1228660345077515,0.19616700708866119},
    {553,-0.015527999959886074,-1.0770269632339478,0.02069300040602684},
    {554,-0.04897100105881691,0.81168299913406372,-0.017252000048756599},
    {555,0.055975999683141708,-0.022529000416398048,-1.7356760501861572},
    {556,-0.0098580000922083855,0.67881399393081665,-0.058180000633001328},
    {557,0.013481000438332558,0.057847999036312103,-0.77255302667617798},
    {558,0.0065609999001026154,-0.1314689964056015,0.67055797576904297},
    {559,0.0071149999275803566,-0.37880599498748779,0.3097899854183197},
    {560,0.0048159998841583729,-0.58470398187637329,0.25602099299430847},
    {561,0.0095319999381899834,-0.30217000842094421,0.4125329852104187},
    {562,-0.02747499942779541,0.59154701232910156,0.017963999882340431},
    {563,-0.039519999176263809,0.96913498640060425,-0.21020300686359406},
    {564,-0.03065899945795536,0.91155898571014404,0.040550000965595245},
    {565,-0.0014680000022053719,-0.60489797592163086,0.16960899531841278},
    {566,0.19077600538730621,0.043515000492334366,0.81892901659011841},
    {567,0.005179000087082386,-0.93617302179336548,0.024937000125646591},
    {568,0.024126000702381134,0.18175500631332397,-0.34185901284217834},
    {569,-0.026383999735116959,-1.2912579774856567,-0.0034280000254511833},
    {570,0.0054139997810125351,-0.046291999518871307,0.25269600749015808},
    {571,0.054216001182794571,-0.012848000042140484,-1.4304540157318115},
    {572,0.00023799999326001853,-0.2667669951915741,0.33588299155235291},
    {573,0.015216999687254429,-0.51367300748825073,0.13005100190639496},
    {574,0.017007999122142792,0.41575899720191956,-0.31241199374198914},
    {575,0.030496999621391296,-0.24820999801158905,0.70828497409820557},
    {576,0.006543000228703022,-0.22637000679969788,0.19184599816799164},
    {577,0.14163999259471893,0.065227001905441284,-0.88809502124786377},
    {578,0.019338000565767288,0.18891200423240662,-0.27397701144218445},
    {579,-0.017324000597000122,-0.94866698980331421,0.02419699914753437},
    {580,-0.0062069999985396862,0.36938399076461792,-0.17494900524616241},
    {581,-0.016109000891447067,0.96159499883651733,-0.20005300641059875},
    {582,-0.10122500360012054,-3.069911003112793,0.11363799870014191},
    {583,-0.0075509999878704548,0.22921000421047211,-0.45645099878311157},
    {584,0.044247999787330627,-0.00031599999056197703,0.39225301146507263},
    {585,-0.11636000126600266,0.95233702659606934,-0.20201599597930908},
    {586,0.0047360002063214779,-0.099177002906799316,0.20370499789714813},
    {587,0.0224590003490448,0.0087280003353953362,-1.0217070579528809},
    {588,-0.012109000235795975,0.64812600612640381,-0.090149000287055969},
    {589,0.056120000779628754,-0.036759998649358749,-1.9275590181350708},
    {590,-0.0087379999458789825,0.69261300563812256,-0.068374998867511749},
    {591,0.0066399998031556606,-0.40569800138473511,0.186257004737854},
    {592,-0.018131999298930168,-0.64518201351165771,0.21976399421691895},
    {593,-0.022718999534845352,0.97776198387145996,-0.18654300272464752},
    {594,0.01270500011742115,-0.10546600073575974,0.37404099106788635},
    {595,-0.013682999648153782,0.6106410026550293,-0.26881098747253418},
    {596,0.031357999891042709,-1.0183910131454468,0.57528597116470337},
    {597,0.093050003051757812,-0.412975013256073,1.009119987487793},
    {598,0.025949999690055847,-0.58587902784347534,0.56606197357177734},
    {599,0.016472000628709793,-0.92857497930526733,0.30924499034881592},
    {600,-0.0018779999809339643,0.11951000243425369,-1.1180130243301392},
    {601,-0.0090129999443888664,-0.57849502563476562,0.33154401183128357},
    {602,0.022547999396920204,-0.38325101137161255,0.52462202310562134},
    {603,-0.037780001759529114,1.1790670156478882,-0.034166999161243439},
    {604,-0.0053799999877810478,-0.86265897750854492,0.11867900192737579},
    {605,-0.023893000558018684,-0.74950599670410156,0.2101140022277832},
    {606,-0.026521999388933182,0.92128598690032959,-0.28252801299095154},
    {607,0.012280000373721123,0.26662799715995789,-0.70013600587844849},
    {608,0.096594996750354767,-0.28453999757766724,0.73168998956680298},
    {609,-0.027414999902248383,-0.61492699384689331,0.15576200187206268},
    {610,-0.015767000615596771,0.57551199197769165,-0.34362199902534485},
    {611,-0.0021100000012665987,0.325996994972229,-0.13008299469947815},
    {612,0.012006999924778938,0.089322999119758606,-0.96025598049163818},
    {613,-0.015421999618411064,0.34449499845504761,-0.46711999177932739},
    {614,-0.0041579999960958958,0.23696300387382507,-0.52563297748565674},
    {615,-0.021185999736189842,-0.74267697334289551,0.21702000498771667},
    {616,-0.017077000811696053,-0.90471798181533813,0.066012002527713776},
    {617,-0.040849998593330383,-0.34446600079536438,0.21503700315952301},
    {618,-0.0081930002197623253,-0.93388599157333374,0.050471000373363495},
    {619,-0.019238000735640526,-0.53203701972961426,0.17240600287914276},
    {620,-0.044192001223564148,0.92075002193450928,-0.22148500382900238},
    {621,-0.062392000108957291,-0.71053802967071533,0.18323899805545807},
    {622,-0.0010079999919980764,-0.87063097953796387,0.055330000817775726},
    {623,0.023870000615715981,-0.22854200005531311,0.52415597438812256},
    {624,0.021391000598669052,-0.3032589852809906,0.55860602855682373},
    {625,0.020254999399185181,0.26901501417160034,-0.70261800289154053},
    {626,-0.028772000223398209,-1.1835030317306519,0.046512000262737274},
    {627,0.0034199999645352364,-0.54652100801467896,0.25962498784065247},
    {628,0.056983001530170441,-0.26982900500297546,0.58170700073242188},
    {629,-0.093892000615596771,-0.91046398878097534,0.19677700102329254},
    {630,0.017699999734759331,-0.44003298878669739,0.21349500119686127},
    {631,0.2284419983625412,0.023605000227689743,0.77171599864959717},
    {632,-0.18287500739097595,0.7922859787940979,-0.24644799530506134},
    {633,-0.069891996681690216,0.80267798900604248,-0.036072000861167908},
    {634,0.015297000296413898,-0.20072300732135773,1.1030600070953369},
    {635,0.006750000175088644,-0.045967999845743179,0.72094500064849854},
    {636,-0.01598300039768219,-0.90357202291488647,0.044987998902797699},
    {637,0.013088000006973743,0.35297098755836487,-0.37710601091384888},
    {638,0.013061000034213066,-0.19583599269390106,1.1198940277099609},
    {639,-0.039907000958919525,-1.3998429775238037,0.19145099818706512},
    {640,0.01502699963748455,0.002360000042244792,-1.1611249446868896},
    {641,-0.020517999306321144,-0.4890809953212738,0.16743400692939758},
    {642,-0.022359000518918037,-1.2202980518341064,-0.011975999921560287},
    {643,-0.0079150004312396049,0.37228098511695862,-0.08506300300359726},
    {644,0.015258000232279301,-0.2941260039806366,0.59406399726867676},
    {645,-0.031665999442338943,-1.4395569562911987,0.13578799366950989},
    {646,-0.03077399916946888,-2.2545371055603027,-0.033971000462770462},
    {647,-0.015483000315725803,0.37700700759887695,0.015847999602556229},
    {648,0.035167001187801361,-0.29446101188659668,0.53159099817276001},
    {649,-0.017906000837683678,-0.99788200855255127,0.16235999763011932},
    {650,-0.0031799999997019768,0.04765700176358223,-0.75249898433685303},
    {651,0.015720000490546227,0.14873799681663513,-0.65375399589538574},
    {652,0.029864000156521797,-0.014952000230550766,-1.2275190353393555},
    {653,0.0029899999499320984,-0.14263699948787689,0.43272799253463745},
    {654,0.084749996662139893,-0.019280999898910522,-1.1946409940719604},
    {655,-0.05872499942779541,-1.7328219413757324,0.1437470018863678},
    {656,0.044755998998880386,-0.24140599370002747,0.54019999504089355},
    {657,0.040369000285863876,0.0057680001482367516,0.56578099727630615},
    {658,0.037735998630523682,0.038180999457836151,-0.79370397329330444},
    {659,0.060752999037504196,0.07645300030708313,1.4813209772109985},
    {660,-0.019832000136375427,-1.6971720457077026,-0.027370000258088112},
    {661,-0.16592699289321899,0.6297600269317627,0.031762998551130295},
    {662,0.069014996290206909,-0.33463200926780701,0.30076700448989868},
    {663,0.011358000338077545,0.22741499543190002,-0.38224700093269348},
    {664,0.0017000000225380063,0.19223800301551819,-0.5273510217666626},
    {665,0.07976900041103363,0.091491997241973877,2.1049048900604248},
    {666,-0.057144001126289368,-1.7452130317687988,-0.040910001844167709},
    {667,0.0073830001056194305,-0.24214799702167511,0.35577800869941711},
    {668,-0.01804099977016449,1.1779999732971191,-0.1767670065164566},
    {669,0.094503000378608704,0.13936099410057068,-1.2993700504302979},
    {670,0.0054210000671446323,-0.54608601331710815,0.13916400074958801},
    {671,0.0070290002040565014,-0.21597200632095337,0.39258098602294922},
    {672,0.034515999257564545,0.063188999891281128,-0.72108101844787598},
    {673,-0.051924999803304672,0.686676025390625,0.063272997736930847},
    {674,-0.069162003695964813,1.7411810159683228,-0.16619299352169037},
    {675,-0.0055229999125003815,0.30694699287414551,-0.16662900149822235},
    {676,0.068599998950958252,-0.21405400335788727,0.7318500280380249},
    {677,-0.067038998007774353,-0.7936059832572937,0.20525799691677094},
    {678,-0.021005000919103622,0.37344399094581604,-0.29618600010871887},
    {679,0.020278999581933022,-0.015200000256299973,0.40555301308631897},
    {680,-0.0471079982817173,1.2116849422454834,-0.17464299499988556},
    {681,0.18768499791622162,-0.022909000515937805,0.69645798206329346},
    {682,-0.043228998780250549,-1.0602480173110962,-0.00055599998449906707},
    {683,0.020004000514745712,-0.032751001417636871,0.53805100917816162},
    {684,0.0080880001187324524,0.037548001855611801,-0.74768900871276855},
    {685,0.027101000770926476,-0.081790000200271606,0.33387100696563721},
    {686,-0.091746002435684204,-1.9213509559631348,-0.03895299881696701},
    {687,-0.01245499961078167,0.4836060106754303,0.018168000504374504},
    {688,0.014649000018835068,-0.19906699657440186,0.72815400362014771},
    {689,0.02910199947655201,0.19871099293231964,-0.49216800928115845},
    {690,0.0087799998000264168,-0.19499599933624268,0.773173987865448},
    {691,-0.054740000516176224,1.8087190389633179,0.068323001265525818},
    {692,-0.014798000454902649,0.78064900636672974,-0.1870959997177124},
    {693,0.025012999773025513,0.15285299718379974,-1.6021020412445068},
    {694,0.04654800146818161,-0.16738200187683105,1.1902060508728027},
    {695,0.017624000087380409,-0.10285499691963196,0.39175900816917419},
    {696,0.16319599747657776,-0.035624001175165176,-1.6098170280456543},
    {697,0.013137999922037125,-0.056359000504016876,0.54158902168273926},
    {698,-0.015665000304579735,0.28063100576400757,-0.31708601117134094},
    {699,0.080554001033306122,0.12640400230884552,-1.0297529697418213},
    {700,0.035363998264074326,0.020752999931573868,-0.79105597734451294},
    {701,0.032986998558044434,0.19057099521160126,-0.83839899301528931},
    {702,0.012195000424981117,0.073729000985622406,-0.62780702114105225},
    {703,0.043065998703241348,0.047384999692440033,1.5712939500808716},
    {704,0.030326999723911285,-0.27314600348472595,0.38572001457214355},
    {705,0.035493001341819763,0.054593998938798904,0.52583402395248413},
    {706,-0.014596999622881413,0.38152599334716797,-0.28332400321960449},
    {707,0.012606999836862087,0.15455099940299988,-0.30501499772071838},
    {708,0.010172000154852867,0.023637000471353531,-0.87217897176742554},
    {709,0.028843000531196594,0.1609099954366684,-0.20277599990367889},
    {710,0.00055100000463426113,-0.61545401811599731,0.080935999751091003},
    {711,0.048344001173973083,-0.84904599189758301,0.56974399089813232},
    {712,0.032460000365972519,-0.81417298316955566,0.44781699776649475},
    {713,0.033339999616146088,-0.36423799395561218,0.67937397956848145},
    {714,0.0064019998535513878,-1.1885459423065186,0.19238699972629547},
    {715,-0.005688999779522419,0.33085298538208008,-0.71334099769592285},
    {716,0.01269800029695034,-0.50990802049636841,0.1137629970908165},
    {717,0.0060549997724592686,-1.0470550060272217,0.20222599804401398},
    {718,0.0026420000940561295,-0.50559401512145996,0.36441200971603394},
    {719,-0.016925999894738197,-0.99541902542114258,0.12602199614048004},
    {720,0.028235999867320061,-0.094137996435165405,0.57780402898788452},
    {721,0.010428999550640583,0.23272900283336639,-0.52569699287414551},
    {722,0.0098860003054141998,-0.10316299647092819,0.47657600045204163},
    {723,0.02601500041782856,-0.0010920000495389104,-1.5581729412078857},
    {724,-0.025537999346852303,-0.65451401472091675,0.1884319931268692},
    {725,-0.0035310001112520695,0.2814059853553772,-0.44575300812721252},
    {726,0.009244999848306179,0.15612000226974487,-0.2137099951505661},
    {727,0.021030999720096588,-0.2917029857635498,0.52234101295471191},
    {728,-0.051063001155853271,1.3661290407180786,0.030465999618172646},
    {729,-0.062330000102519989,1.220702052116394,-0.22434400022029877},
    {730,-0.032963000237941742,-0.82016801834106445,0.14531899988651276},
    {731,-0.037418000400066376,-1.221809983253479,0.019448999315500259},
    {732,0.12402799725532532,0.12082300335168839,-0.98729300498962402},
    {733,-0.0089229997247457504,-1.168848991394043,0.021105000749230385},
    {734,-0.059879999607801437,-1.0689330101013184,0.19860200583934784},
    {735,0.0062620001845061779,-0.36229598522186279,0.38000801205635071},
    {736,-0.017673000693321228,0.49094098806381226,-0.14606699347496033},
    {737,0.017579000443220139,0.5872809886932373,-0.27774399518966675},
    {738,0.0051560001447796822,-0.075194999575614929,0.60193097591400146},
    {739,-0.010599999688565731,0.27637401223182678,-0.3779430091381073},
    {740,0.2088409960269928,-0.0053599998354911804,1.0317809581756592},
    {741,-0.026412999257445335,0.8233640193939209,-0.22480599582195282},
    {742,0.058892000466585159,0.13098299503326416,-1.1853699684143066},
    {743,-0.011579000391066074,-0.90667802095413208,0.044126998633146286},
    {744,0.045988000929355621,0.010143999941647053,1.0740900039672852},
    {745,-0.02283800020813942,1.7791990041732788,-0.17315499484539032},
    {746,-0.0081709995865821838,0.57386302947998047,-0.074106000363826752},
    {747,0.0035359999164938927,-0.32072898745536804,0.40182501077651978},
    {748,0.049444999545812607,0.19288000464439392,-1.216670036315918},
    {749,0.0035139999818056822,0.069568000733852386,-0.71323698759078979},
    {750,-0.030996000394225121,-0.388621985912323,0.18098799884319305},
    {751,0.086452998220920563,-0.025792999193072319,-1.5453219413757324},
    {752,-0.13652600347995758,-1.9199420213699341,0.16613300144672394},
    {753,-0.0057689999230206013,-1.2822589874267578,-0.015907999128103256},
    {754,-0.017899999395012856,-0.4040989875793457,0.23591600358486176},
    {755,-0.01996999979019165,-0.72891902923583984,0.056235000491142273},
    {756,-0.057493001222610474,0.57830798625946045,-0.015796000137925148},
    {757,-0.083056002855300903,0.91511601209640503,-0.21121400594711304},
    {758,-0.053771000355482101,-0.51931297779083252,0.1857600063085556},
    {759,-0.0083670001477003098,0.24109700322151184,-0.39648601412773132},
    {760,0.055406998842954636,0.16771200299263,-2.5664970874786377},
    {761,-0.067180998623371124,-1.3658570051193237,-0.014232000336050987},
    {762,-0.023900000378489494,-1.7084569931030273,0.16507799923419952},
    {763,0.0055949999950826168,-0.31373998522758484,0.32837900519371033},
    {764,0.021294999867677689,0.14953400194644928,-0.48579800128936768},
    {765,-0.024613000452518463,0.74346399307250977,-0.22305199503898621},
    {766,-0.01962600089609623,-0.40918299555778503,0.18893200159072876},
    {767,-0.053266000002622604,0.81381601095199585,-0.20853699743747711},
    {768,0.0071290000341832638,0.32996100187301636,-0.59937399625778198},
    {769,-0.02248699963092804,-1.2551610469818115,-0.020413000136613846},
    {770,-0.082310996949672699,1.3821430206298828,0.059308998286724091},
    {771,0.13097000122070312,-0.035843998193740845,-1.5396369695663452},
    {772,0.014293000102043152,-0.18475200235843658,0.37455001473426819},
    {773,0.0063479999080300331,-0.44901099801063538,0.13876999914646149},
    {774,-0.046055000275373459,0.67832601070404053,-0.017071999609470367},
    {775,0.057693999260663986,-0.01195599976927042,-1.2261159420013428},
    {776,-0.0060609998181462288,0.33958598971366882,0.00062800000887364149},
    {777,-0.052163001149892807,-1.0621069669723511,-0.013779999688267708},
    {778,0.04657299816608429,0.14538800716400146,-1.238455057144165},
    {779,0.0075309998355805874,-0.24467700719833374,0.51377099752426147},
    {780,0.021615000441670418,0.13072599470615387,-0.7099679708480835},
    {781,-0.017864000052213669,-1.0474660396575928,0.00049599999329075217},
    {782,-0.037195000797510147,-1.512673020362854,0.14801399409770966},
    {783,-0.00031100001069717109,0.13971500098705292,-0.46867498755455017},
    {784,0.025042999535799026,0.28632000088691711,-0.41794699430465698},
    {785,0.0093449996784329414,-0.27336201071739197,0.43444699048995972},
    {786,0.032363999634981155,0.18438899517059326,-0.95019298791885376},
    {787,-0.0062299999408423901,0.32581999897956848,-0.30815601348876953},
    {788,0.051488999277353287,0.11416000127792358,-1.9795479774475098},
    {789,-0.026449000462889671,-1.1067299842834473,-0.0085519999265670776},
    {790,-0.015420000068843365,0.80138701200485229,-0.032035000622272491},
    {791,0.019456999376416206,-0.26449498534202576,0.38753899931907654},
    {792,0.03362099826335907,0.016052000224590302,0.58840900659561157},
    {793,0.028906000778079033,0.015216000378131866,-0.94723600149154663},
    {794,0.00020300000323913991,-0.30766001343727112,0.2123589962720871},
    {795,-0.049141999334096909,-1.6058609485626221,-0.031094999983906746},
    {796,0.076425999402999878,0.074758999049663544,1.1639410257339478},
    {797,0.02389799989759922,-0.0064320000819861889,-1.1150749921798706},
    {798,0.0038970001041889191,-0.24105699360370636,0.20858900249004364},
    {799,-0.089445002377033234,1.9157789945602417,-0.15721100568771362},
    {800,-0.015008999966084957,-0.25174099206924438,0.18179899454116821},
    {801,-0.011145999655127525,-0.69349497556686401,0.044927999377250671},
    {802,0.094578996300697327,0.18102100491523743,-0.74978601932525635},
    {803,0.55038899183273315,-0.030974000692367554,-1.6746139526367188},
    {804,0.041381001472473145,0.063910000026226044,0.76561200618743896},
    {805,0.024771999567747116,0.011380000039935112,-0.88559401035308838},
    {806,0.050999000668525696,0.14890299737453461,-2.463421106338501},
    {807,-0.016893999651074409,0.38870999217033386,-0.29880300164222717},
    {808,-0.12162300199270248,-1.5542800426483154,0.16300800442695618},
    {809,-0.0036049999762326479,0.21842800080776215,-0.3731209933757782},
    {810,0.11575400084257126,-0.047061000019311905,0.59403699636459351},
    {811,0.036903999745845795,-0.25508600473403931,0.55397301912307739},
    {812,0.011483999900519848,-0.1812949925661087,0.40682798624038696},
    {813,-0.020233999937772751,0.54311197996139526,-0.23822399973869324},
    {814,-0.028765000402927399,-0.69172298908233643,0.15943300724029541},
    {815,-0.0058320001699030399,0.29447799921035767,-0.34005999565124512},
    {816,-0.055468998849391937,0.9220079779624939,0.094093002378940582},
    {817,-0.014801000244915485,-0.79539698362350464,0.031521998345851898},
    {818,-0.0070940000005066395,0.33096000552177429,-0.050886999815702438},
    {819,-0.045124001801013947,-1.3719749450683594,-0.021408999338746071},
    {820,0.064377002418041229,0.063901998102664948,0.91478300094604492},
    {821,-0.014727000147104263,0.36050599813461304,-0.28614500164985657},
    {822,0.045007001608610153,-0.15619699656963348,0.53160297870635986},
    {823,-0.0011330000124871731,0.13422900438308716,-0.44358900189399719},
    {824,0.049451000988483429,0.10571800172328949,-2.5589139461517334},
    {825,0.029102999716997147,-0.010088000446557999,-1.1073939800262451},
    {826,0.034786000847816467,-0.0027719999197870493,0.56700998544692993},
    {827,-0.0061309998854994774,-0.46889400482177734,0.12636399269104004},
    {828,0.015525000169873238,-0.0084279999136924744,0.87469202280044556},
    {829,0.0029249999206513166,-0.34434300661087036,0.20851600170135498},
    {830,-0.053571000695228577,1.4982949495315552,0.057328000664710999},
    {831,-0.019217999652028084,-0.99234098196029663,-0.0093919998034834862},
    {832,-0.055282998830080032,-0.57682299613952637,0.1686059981584549},
    {833,0.056336000561714172,-0.033775001764297485,-1.3889650106430054},
    {834,-0.023824000731110573,0.40182098746299744,0.0018360000103712082},
    {835,0.0017810000572353601,0.18145999312400818,-0.41743400692939758},
    {836,-0.037689000368118286,0.54683101177215576,0.018219999969005585},
    {837,-0.02414499968290329,0.68352097272872925,-0.19650200009346008},
    {838,0.027444999665021896,-0.8998420238494873,0.51876497268676758},
    {839,0.1155410036444664,-0.56524401903152466,0.70551300048828125},
    {840,-0.022297000512480736,0.36079999804496765,-0.66864597797393799},
    {841,0.013325000181794167,-0.55573397874832153,0.3578999936580658},
    {842,-0.0038060001097619534,-1.0713000297546387,0.18850000202655792},
    {843,-0.002681999932974577,-0.71584302186965942,0.26344498991966248},
    {844,0.003381999908015132,-0.46930798888206482,0.26658400893211365},
    {845,0.037643000483512878,0.21098700165748596,-1.0804339647293091},
    {846,-0.013861999846994877,0.66912001371383667,-0.27942800521850586},
    {847,-0.0027350001037120819,-0.95332300662994385,0.24051299691200256},
    {848,-0.038336999714374542,0.81432801485061646,-0.24919399619102478},
    {849,-0.034697998315095901,1.2330100536346436,0.0068600000813603401},
    {850,0.023360999301075935,-0.30794700980186462,0.70714497566223145},
    {851,0.035057999193668365,0.21205900609493256,-1.4399830102920532},
    {852,-0.013256999664008617,-0.9026070237159729,0.048610001802444458},
    {853,0.012740000151097775,0.22655199468135834,-0.4464380145072937},
    {854,0.0036400000099092722,-0.39817899465560913,0.34665399789810181},
    {855,0.10064700245857239,0.18383599817752838,-1.3410769701004028},
    {856,0,0.15536400675773621,-0.51582497358322144},
    {857,0.011708999983966351,0.21651400625705719,-0.72705197334289551},
    {858,-0.035964999347925186,-1.478950023651123,-0.024317000061273575},
    {859,-0.021236000582575798,-0.16844099760055542,0.195265993475914},
    {860,0.01487400010228157,0.037335999310016632,-0.87557297945022583},
    {861,-0.005140999797731638,0.33466500043869019,-0.24109700322151184},
    {862,0.023450000211596489,0.0055320002138614655,-1.2509720325469971},
    {863,-0.025062000378966331,0.45212399959564209,-0.084469996392726898},
    {864,-0.00077400001464411616,0.1524990051984787,-0.48486500978469849},
    {865,-0.040483999997377396,-1.3024920225143433,0.1798350065946579},
    {866,0.028170999139547348,-0.24410900473594666,0.62271100282669067},
    {867,0.045692998915910721,0.028122000396251678,0.92394399642944336},
    {868,0.039707001298666,-0.22332799434661865,0.77674001455307007},
    {869,0.050517000257968903,0.20319999754428864,-1.0895930528640747},
    {870,-0.017266999930143356,0.68598401546478271,-0.23304499685764313},
    {871,0.08018600195646286,-0.010292000137269497,0.61881101131439209},
    {872,0.097676001489162445,-0.20070299506187439,1.0088349580764771},
    {873,-0.015572000294923782,0.47615298628807068,0.045623999089002609},
    {874,-0.015305000357329845,-1.1077369451522827,0.0045239999890327454},
    {875,-0.016485000029206276,1.0152939558029175,0.016327999532222748},
    {876,-0.026141999289393425,0.41723299026489258,-0.28645500540733337},
    {877,0.0088679995387792587,0.21404999494552612,-0.1677280068397522},
    {878,-0.026886999607086182,-1.1564220190048218,-0.010324000380933285},
    {879,0.0077789998613297939,0.35359498858451843,-0.29611301422119141},
    {880,-0.015974000096321106,-1.5374109745025635,-0.029958000406622887},
    {881,0.02086699940264225,0.20244100689888,-0.71270197629928589},
    {882,0.085482001304626465,-0.025932999327778816,-1.5156569480895996},
    {883,0.023872999474406242,0.16803400218486786,-0.3880620002746582},
    {884,-0.039105001837015152,-1.1958349943161011,-0.020361000671982765},
    {885,-0.077946998178958893,-1.0898950099945068,0.14530299603939056},
    {886,-0.016876000910997391,0.28049701452255249,-0.4133630096912384},
    {887,0.118756003677845,-0.043490998446941376,0.41263699531555176},
    {888,0.1562419980764389,-0.26429599523544312,0.55127799510955811},
    {889,-0.045908000320196152,0.60189199447631836,0.018921000882983208},
    {890,-0.01030999980866909,0.38152998685836792,-0.29507899284362793},
    {891,0.095769003033638,0.13246500492095947,-0.46266800165176392},
    {892,0.013686999678611755,0.11738699674606323,-0.51664102077484131},
    {893,0.0023990001063793898,-0.34007599949836731,0.20953500270843506},
    {894,0.033264998346567154,-0.17052799463272095,1.4366799592971802},
    {895,-0.033206000924110413,0.61295700073242188,-0.041549999266862869},
    {896,0.0027979998849332333,-0.48554301261901855,0.13372699916362762},
    {897,-0.065792001783847809,-4.0257668495178223,0.10876700282096863},
    {898,0.0021430000197142363,-0.39179998636245728,0.22427099943161011},
    {899,0.022363999858498573,-0.086429998278617859,0.37785199284553528},
    {900,-0.057410001754760742,1.14540696144104,-0.19736599922180176},
    {901,0.0066550001502037048,-0.021105000749230385,0.58453398942947388},
    {902,0.012326999567449093,0.037817001342773438,-0.66987001895904541},
    {903,-0.0081869997084140778,0.56366002559661865,-0.076877996325492859},
    {904,0.036681000143289566,-0.17343300580978394,1.1670149564743042},
    {905,-0.4022040069103241,1.2640819549560547,0.04339899867773056},
    {906,-0.022126000374555588,0.66978102922439575,-0.21605299413204193},
    {907,-0.013156999833881855,-0.41198599338531494,0.20215000212192535},
    {908,-0.012860000133514404,-0.91582697629928589,0.039232999086380005},
    {909,0.021627999842166901,0.0038719999138265848,0.35668200254440308},
    {910,0.011896000243723392,-0.37303900718688965,0.19235099852085114},
    {911,-0.019548999145627022,-0.42374899983406067,0.24429599940776825},
    {912,0.064444996416568756,-0.16558900475502014,1.2697030305862427},
    {913,0.10898499935865402,0.14894300699234009,-2.1534640789031982},
    {914,-0.034077998250722885,1.3779460191726685,-0.16198499500751495},
    {915,-0.0037489999085664749,-0.33828601241111755,0.21152900159358978},
    {916,-0.010971999727189541,0.76517897844314575,-0.19692599773406982},
    {917,-0.011485000140964985,-0.69271200895309448,0.21657100319862366},
    {918,0.025984000414609909,-0.011983999982476234,-0.99697297811508179},
    {919,0.0042159999720752239,-0.10205700248479843,0.48884400725364685},
    {920,-0.047697000205516815,1.066601037979126,-0.17576299607753754},
    {921,0.00040300001273863018,0.185248002409935,-0.74790000915527344},
    {922,0.11539600044488907,-0.22019700706005096,0.54509997367858887},
    {923,0.016021000221371651,0.25487500429153442,-0.5074009895324707},
    {924,0.056632000952959061,-0.011256000027060509,-0.95968097448348999},
    {925,-0.010726000182330608,-0.28544700145721436,0.16994799673557281},
    {926,0.1242000013589859,-0.036139998584985733,-1.3132710456848145},
    {927,-0.0053799999877810478,0.33092701435089111,0.013307999819517136},
    {928,0.011908000335097313,-0.34830299019813538,0.24041900038719177},
    {929,-0.043007999658584595,-1.4390469789505005,0.15599599480628967},
    {930,-0.033149998635053635,-1.1805850267410278,-0.012347999960184097},
    {931,-0.021341999992728233,2.2119441032409668,0.062737002968788147},
    {932,-0.012218999676406384,-1.8709750175476074,-0.045499999076128006},
    {933,-0.016860999166965485,-0.7691270112991333,0.15330000221729279},
    {934,-0.0024999999441206455,-0.62987399101257324,0.051600001752376556},
    {935,-0.045037999749183655,0.85428899526596069,0.0062600001692771912},
    {936,0.039057999849319458,-0.032458998262882233,-1.3325669765472412},
    {937,0.0066720000468194485,-0.19423599541187286,0.37328699231147766},
    {938,-0.016361000016331673,2.0605869293212891,-0.15042699873447418},
    {939,0.0061719999648630619,-0.11610999703407288,0.25455400347709656},
    {940,0.045722000300884247,-0.016340000554919243,-1.0449140071868896},
    {941,0.0041209999471902847,-0.041997998952865601,0.39680999517440796},
    {942,-0.00017800000205170363,-0.6642259955406189,0.033443000167608261},
    {943,0.0071109998971223831,-0.058231998234987259,0.37857300043106079},
    {944,-0.049864001572132111,0.61019402742385864,-0.21005700528621674},
    {945,-0.025011999532580376,-0.57100099325180054,0.1784839928150177},
    {946,0.030939999967813492,0.056363001465797424,-0.64731001853942871},
    {947,0.046271000057458878,0.17482399940490723,-0.98909401893615723},
    {948,-0.0031870000530034304,-0.66804802417755127,0.032267000526189804},
    {949,-0.024351999163627625,0.29444900155067444,-0.0013599999947473407},
    {950,0.011974000371992588,-0.28345099091529846,0.47171199321746826},
    {951,0.01307000033557415,-0.10834600031375885,0.57193297147750854},
    {952,0.05916300043463707,-0.050939001142978668,-1.9059720039367676},
    {953,-0.041094999760389328,0.45104598999023438,-0.0097599998116493225},
    {954,-0.08398900181055069,-2.0349199771881104,-0.051019001752138138},
    {955,0.044619001448154449,0.17041100561618805,-1.2278720140457153},
    {956,0.024419000372290611,-0.021796999499201775,-1.0822949409484863},
    {957,-0.0043870001100003719,0.30466699600219727,-0.37066599726676941},
    {958,0.024607999250292778,-0.31169500946998596,0.2365729957818985},
    {959,-0.085182003676891327,-1.7982350587844849,0.15254299342632294},
    {960,0.021844999864697456,-0.051888000220060349,-1.9017189741134644},
    {961,-0.016829000785946846,0.21025900542736053,0.021656999364495277},
    {962,0.032547999173402786,-0.20292599499225616,0.60944002866744995},
    {963,0.0024709999561309814,-0.95371198654174805,0.18568399548530579},
    {964,0.05541599914431572,-0.14405299723148346,2.1506340503692627},
    {965,-0.10635499656200409,-1.0911970138549805,0.13228000700473785},
    {966,-0.0079889995977282524,0.10253400355577469,-0.5174490213394165},
    {967,0.075567997992038727,0.058965001255273819,1.2354209423065186},
    {968,-0.092805996537208557,-1.3431650400161743,-0.034462999552488327},
    {969,0.049431998282670975,0.049601998180150986,1.6054730415344238},
    {970,-0.011772999539971352,-1.0261050462722778,-0.004155999980866909},
    {971,0.085886001586914062,0.084642998874187469,0.95220798254013062},
    {972,0.081031002104282379,-0.14687100052833557,1.9359990358352661},
    {973,-0.033840999007225037,0.65889501571655273,-0.69755297899246216},
    {974,0.015410000458359718,-0.90728402137756348,0.30478599667549133},
    {975,0.054905999451875687,-0.4977479875087738,0.57132601737976074},
    {976,0.021390000358223915,-0.42565199732780457,0.58096802234649658},
    {977,0.0078849997371435165,-0.47905999422073364,0.43016499280929565},
    {978,-0.037544999271631241,0.50861597061157227,-0.19985899329185486},
    {979,0.15925799310207367,-0.23263600468635559,1.0993319749832153},
    {980,-0.068939998745918274,0.40569001436233521,0.056855000555515289},
    {981,-0.033695001155138016,0.45132800936698914,-0.3333280086517334},
    {982,-0.063314996659755707,-0.85015702247619629,0.2234169989824295},
    {983,0.0073699997738003731,-0.93082201480865479,0.059216998517513275},
    {984,-0.0095969997346401215,-1.2794899940490723,0.18447299301624298},
    {985,-0.13067999482154846,0.58426898717880249,-0.26007199287414551},
    {986,0.057402998208999634,-0.053789000958204269,0.71175599098205566},
    {987,-0.0072340001352131367,-0.86962199211120605,0.075214996933937073},
    {988,0.031098999083042145,-0.07500699907541275,0.90781599283218384},
    {989,0.035854000598192215,-0.24795499444007874,0.72272098064422607},
    {990,-0.03153499960899353,-1.1238329410552979,0.20988300442695618},
    {991,-0.019437000155448914,-1.4499390125274658,-0.01510000042617321},
    {992,-0.0072420001961290836,0.53864902257919312,-0.11375399678945541},
    {993,0.0081639997661113739,0.066889002919197083,-0.76872897148132324},
    {994,-0.043653000146150589,1.1413530111312866,0.040217000991106033},
    {995,0.026569999754428864,-0.24719099700450897,0.59295099973678589},
    {996,0.032216999679803848,-0.040024999529123306,0.32688000798225403},
    {997,-0.072236001491546631,0.58729398250579834,-0.2539600133895874},
    {998,0.031424999237060547,0.1531510055065155,-0.56042098999023438},
    {999,-0.00047699999413453043,0.16958899796009064,-0.52626699209213257},
    {1000,0.002718999981880188,-0.14944599568843842,0.29658699035644531},
    {1001,0.032875001430511475,-0.39943501353263855,0.25156599283218384},
    {1002,-0.014553000219166279,0.27972599864006042,-0.47203800082206726},
    {1003,0.03801799938082695,-0.0029200001154094934,-1.130005955696106},
    {1004,0.0028659999370574951,0.41111800074577332,-0.26220801472663879},
    {1005,-0.041606999933719635,-1.4293819665908813,-0.019132999703288078},
    {1006,-0.024802999570965767,-0.25013598799705505,0.15978699922561646},
    {1007,0.010098000057041645,0.043738998472690582,-0.69986099004745483},
    {1008,-0.02094700001180172,-0.94137799739837646,0.23204000294208527},
    {1009,0.022458000108599663,-0.27185800671577454,0.45319199562072754},
    {1010,-0.037110999226570129,-1.031466007232666,0.14421799778938293},
    {1011,-0.010648000054061413,0.63107001781463623,-0.25520798563957214},
    {1012,0.05542299896478653,0.16206599771976471,-1.7722640037536621},
    {1013,0.021601999178528786,-0.25016099214553833,0.5411980152130127},
    {1014,8.7000000348780304e-05,-0.29008901119232178,0.33507999777793884},
    {1015,0.014406000263988972,-0.0078840004280209541,-1.1677219867706299},
    {1016,0.10777399688959122,0.11292000114917755,-2.4940319061279297},
    {1017,0.035943999886512756,-0.19480599462985992,0.95757502317428589},
    {1018,-0.0039510000497102737,0.30927801132202148,-0.25530201196670532},
    {1019,0.020942000672221184,-0.0076319999061524868,-1.0086350440979004},
    {1020,-0.029877999797463417,-0.46027699112892151,0.1950719952583313},
    {1021,0.025971999391913414,-0.012187999673187733,-1.0035500526428223},
    {1022,0.010603000409901142,-0.075969003140926361,0.41669899225234985},
    {1023,0.0085819996893405914,-0.26648598909378052,0.39111500978469849},
    {1024,0.021270999684929848,0.1827390044927597,-0.36052298545837402},
    {1025,0.074518002569675446,-0.18938399851322174,0.92658001184463501},
    {1026,0.0046569998376071453,-0.14506199955940247,0.33294600248336792},
    {1027,0.0017119999974966049,-0.52464002370834351,0.089879997074604034},
    {1028,0.00098500004969537258,-0.38381999731063843,0.24392999708652496},
    {1029,0.028233999386429787,-0.0057879998348653316,-1.261713981628418},
    {1030,-0.032678000628948212,-0.57953298091888428,0.1695529967546463},
    {1031,0.022536000236868858,0.022281000390648842,-0.8786960244178772},
    {1032,-0.021657999604940414,-0.6510850191116333,0.12966899573802948},
    {1033,0.0076799998059868813,-0.33965200185775757,0.22013300657272339},
    {1034,0.014592000283300877,0.15077300369739532,-0.50452399253845215},
    {1035,0.027868000790476799,-0.25045299530029297,0.4574199914932251},
    {1036,0.0056940000504255295,-0.10948500037193298,0.55757802724838257},
    {1037,-0.010002999566495419,-0.97366297245025635,0.018467999994754791},
    {1038,-0.0040719998069107533,0.38222199678421021,-0.1692110002040863},
    {1039,-0.022593999281525612,-1.0391089916229248,0.0051839998923242092},
    {1040,-0.039579998701810837,-5.510922908782959,0.11163999885320663},
    {1041,-0.017537999898195267,0.95485800504684448,-0.18584500253200531},
    {1042,0.0090300003066658974,0.010436000302433968,0.82114797830581665},
    {1043,-0.0079539995640516281,0.22632899880409241,-0.34568199515342712},
    {1044,0.027091000229120255,0.16430099308490753,-1.3926379680633545},
    {1045,-0.020625999197363853,-0.86366099119186401,0.0023880000226199627},
    {1046,-0.0719899982213974,-2.8192629814147949,0.11570499837398529},
    {1047,-0.026964999735355377,-1.2946130037307739,-0.024661000818014145},
    {1048,-0.047377999871969223,-0.81306397914886475,0.1183139979839325},
    {1049,-0.10895600169897079,0.65937900543212891,-0.20843900740146637},
    {1050,0.01357400044798851,0.0074240001849830151,0.53152197599411011},
    {1051,-0.0066920001991093159,0.30655801296234131,-0.31084299087524414},
    {1052,-0.0039070001803338528,0.25576499104499817,-0.052932001650333405},
    {1053,-0.037613000720739365,-1.4350049495697021,-0.015448000282049179},
    {1054,0.0086329998448491096,-0.16884399950504303,0.42124900221824646},
    {1055,-0.032097000628709793,-0.64979398250579834,0.041110001504421234},
    {1056,0.058495998382568359,-0.052963998168706894,0.63368302583694458},
    {1057,-0.040901999920606613,-0.92101097106933594,0.0090640000998973846},
    {1058,-0.01992500014603138,0.53759998083114624,-0.062996998429298401},
    {1059,-0.0046020001173019409,-0.54333502054214478,0.084104999899864197},
    {1060,0.016824999824166298,0.1556369960308075,-0.40171200037002563},
    {1061,0.0094790002331137657,-0.24245299398899078,0.51509499549865723},
    {1062,-0.019534999504685402,-0.5111839771270752,0.13831999897956848},
    {1063,0.010746000334620476,-0.21854999661445618,0.62828701734542847},
    {1064,0.037927001714706421,0.1164029985666275,-2.7301959991455078},
    {1065,0.016390999779105186,-0.01463599968701601,-1.0797250270843506},
    {1066,-0.019785000011324883,1.2166420221328735,0.033275000751018524},
    {1067,0.011067000217735767,-0.2538830041885376,0.44038599729537964},
    {1068,0.0052479999139904976,0.22496800124645233,-0.24216499924659729},
    {1069,-0.011141999624669552,0.25018098950386047,-0.30811500549316406},
    {1070,-0.010666999965906143,-0.32729101181030273,0.26168298721313477},
    {1071,0.1054529994726181,-0.055750001221895218,-1.9605729579925537},
    {1072,0.054827999323606491,-0.0019519999623298645,0.73866099119186401},
    {1073,0.017760999500751495,-0.30647200345993042,0.26346999406814575},
    {1074,-0.031185999512672424,-0.24600900709629059,0.17082199454307556},
    {1075,-0.057296000421047211,0.47033500671386719,-0.26048299670219421},
    {1076,-0.011312000453472137,0.38628900051116943,-0.28817000985145569},
    {1077,0.030592000111937523,-0.048826001584529877,-1.7638969421386719},
    {1078,0.0018489999929443002,0.21099899709224701,-0.025940999388694763},
    {1079,0.01141900010406971,-0.16829599440097809,1.027866005897522},
    {1080,0.081403002142906189,0.11531999707221985,-1.2482399940490723},
    {1081,0.053495999425649643,-0.046303998678922653,-1.7165969610214233},
    {1082,-0.023948000743985176,-0.40246599912643433,0.20562100410461426},
    {1083,0.0067690000869333744,-0.33152300119400024,0.20683400332927704},
    {1084,-0.032343998551368713,-0.72632801532745361,0.20073500275611877},
    {1085,0.037863001227378845,-0.15631000697612762,1.6697460412979126},
    {1086,0.015440000221133232,0.19487400352954865,-0.35384199023246765},
    {1087,-0.044376000761985779,0.82093602418899536,-0.18193599581718445},
    {1088,-0.02310200035572052,-0.4304409921169281,0.12375400215387344},
    {1089,0.01940000057220459,-0.029726000502705574,-1.1597590446472168},
    {1090,0.10385700315237045,0.11149899661540985,-4.6835222244262695},
    {1091,-0.018964000046253204,2.1773819923400879,-0.14544400572776794},
    {1092,0.038750998675823212,-0.049446001648902893,0.34018298983573914},
    {1093,0.022766999900341034,-0.32802999019622803,0.30531400442123413},
    {1094,-0.031357001513242722,1.1520819664001465,0.027305999770760536},
    {1095,0.0096909999847412109,-0.38799500465393066,0.21512599289417267},
    {1096,-0.049284998327493668,-1.6774909496307373,0.15774199366569519},
    {1097,-0.039510998874902725,-0.97647899389266968,-0.010552000254392624},
    {1098,0.047997999936342239,0.20843900740146637,-0.68992799520492554},
    {1099,0.051422998309135437,-0.16665300726890564,1.2149239778518677},
    {1100,0.014279999770224094,0.23627699911594391,-0.41396799683570862},
    {1101,-0.091611996293067932,-0.92830902338027954,-0.018345000222325325},
    {1102,0.0065080001950263977,-0.73647201061248779,0.1949709951877594},
    {1103,0.035723000764846802,0.14197799563407898,-0.42089301347732544},
    {1104,0.050638001412153244,0.011644000187516212,0.78486597537994385},
    {1105,-0.014613999985158443,-1.1909500360488892,-0.035128001123666763},
    {1106,-0.038662999868392944,2.4314730167388916,0.065647996962070465},
    {1107,-0.04034699872136116,0.71755301952362061,-0.19108299911022186},
    {1108,0.023902000859379768,0.15646199882030487,-0.79294800758361816},
    {1109,0.0085640000179409981,-0.81450700759887695,0.58875298500061035},
    {1110,-0.13292600214481354,0.93213397264480591,-0.29367300868034363},
    {1111,0.0098400004208087921,-0.56462901830673218,0.41647699475288391},
    {1112,0.00508899986743927,-0.79232800006866455,0.16975000500679016},
    {1113,-0.061039000749588013,-1.4169000387191772,0.02502099983394146},
    {1114,-0.00046599999768659472,0.37982499599456787,-0.41567099094390869},
    {1115,0.0033889999613165855,-0.40768599510192871,0.35548499226570129},
    {1116,0.021006999537348747,-0.24080100655555725,0.86112701892852783},
    {1117,0.007555999793112278,-0.87467199563980103,0.098572000861167908},
    {1118,0.024779999628663063,0.15566200017929077,-0.69229799509048462},
    {1119,-0.035620000213384628,-1.1472270488739014,0.0363599993288517},
    {1120,0.01981000043451786,0.15516200661659241,-0.69520097970962524},
    {1121,0.015019999817013741,0.041990000754594803,-0.96622800827026367},
    {1122,-0.023137999698519707,0.43396899104118347,0.0024160000029951334},
    {1123,-0.01874300092458725,0.43481099605560303,-0.32522499561309814},
    {1124,0.45080000162124634,-0.094573996961116791,0.72421300411224365},
    {1125,0.011854999698698521,-0.38133099675178528,0.30098399519920349},
    {1126,-0.024830000475049019,0.89300602674484253,-0.10295899957418442},
    {1127,-0.044743001461029053,0.86280298233032227,-0.21716499328613281},
    {1128,-0.014600000344216824,0.60069400072097778,-0.15906299650669098},
    {1129,-0.024527000263333321,-1.5872869491577148,-0.021817000582814217},
    {1130,0.023024000227451324,0.16853399574756622,-0.38106900453567505},
    {1131,-0.024917000904679298,0.50810897350311279,-0.27279898524284363},
    {1132,0.0010130000300705433,-0.43138799071311951,0.26438099145889282},
    {1133,0.015603000298142433,-0.31624200940132141,0.55715900659561157},
    {1134,-0.02668599970638752,1.0553920269012451,0.02907400019466877},
    {1135,0.0013940000208094716,-0.71873801946640015,0.065390996634960175},
    {1136,-0.00064799998654052615,0.24884399771690369,-0.20978200435638428},
    {1137,-0.031888000667095184,-0.68844497203826904,0.063589997589588165},
    {1138,-0.0049290000461041927,-0.59152501821517944,0.27943599224090576},
    {1139,0.031168000772595406,0.04522399976849556,-0.88639199733734131},
    {1140,-0.033663000911474228,-0.61590200662612915,0.157492995262146},
    {1141,0.011966999620199203,-0.30606698989868164,0.42293301224708557},
    {1142,-0.034680001437664032,-1.373494029045105,0.15908700227737427},
    {1143,0.0099290004000067711,-0.558601975440979,0.12119200080633163},
    {1144,0.059574998915195465,0.004972000140696764,0.82055401802062988},
    {1145,-0.065428003668785095,1.5651429891586304,-0.16817499697208405},
    {1146,-0.092895999550819397,-1.5794529914855957,0.14661799371242523},
    {1147,-0.041184000670909882,-1.5518720149993896,-0.029969999566674232},
    {1148,0.021447999402880669,0.17196300625801086,-0.69343197345733643},
    {1149,-0.02556999959051609,-1.3061310052871704,-0.024336999282240868},
    {1150,-0.041200999170541763,-1.3821059465408325,0.1480180025100708},
    {1151,-0.01766899973154068,-0.70889997482299805,0.036524001508951187},
    {1152,0.0090060001239180565,-0.040913999080657959,0.80373102426528931},
    {1153,-0.011652999557554722,0.57546800374984741,-0.24991700053215027},
    {1154,-0.0074780001305043697,-0.492808997631073,0.19810900092124939},
    {1155,0.00085499999113380909,-0.48858100175857544,0.13563099503517151},
    {1156,-0.030538000166416168,-0.60278397798538208,0.18522000312805176},
    {1157,-0.018846999853849411,0.23565599322319031,-0.35136300325393677},
    {1158,-0.0081129996106028557,-0.081304997205734253,0.21069599688053131},
    {1159,-0.034830000251531601,-1.2065670490264893,-0.01425199955701828},
    {1160,0.01902100071310997,0.23349900543689728,-0.45664900541305542},
    {1161,-0.019004000350832939,-0.81075799465179443,0.013140000402927399},
    {1162,-0.089057996869087219,0.61542397737503052,0.032983001321554184},
    {1163,0.0068620000965893269,-0.29583099484443665,0.27003699541091919},
    {1164,-0.028240999206900597,-0.61102700233459473,0.17357499897480011},
    {1165,-0.00032099999953061342,-0.53322899341583252,0.068539001047611237},
    {1166,-0.10829100012779236,-1.2879559993743896,0.11801700294017792},
    {1167,0.015878999605774879,-0.17072600126266479,1.1103910207748413},
    {1168,0.0086859995499253273,-0.10995099693536758,0.46010500192642212},
    {1169,-0.025234999135136604,1.0220669507980347,-0.18694299459457397},
    {1170,-0.013508999720215797,-0.78316599130630493,0.14202600717544556},
    {1171,-0.0077149998396635056,-0.880607008934021,0.011060000397264957},
    {1172,0.071580000221729279,0.11369399726390839,-1.1032789945602417},
    {1173,-0.013554000295698643,-0.81096500158309937,0.0034080001059919596},
    {1174,0.002945000072941184,-0.072879999876022339,0.34998100996017456},
    {1175,-0.050833001732826233,-1.2868590354919434,-0.028842000290751457},
    {1176,-0.0087989997118711472,0.47613599896430969,-0.14690400660037994},
    {1177,0.21424399316310883,-0.059702001512050629,-2.4802260398864746},
    {1178,0.013962999917566776,0.17420299351215363,-0.43911001086235046},
    {1179,0.04250200092792511,-0.19965299963951111,0.70654797554016113},
    {1180,0.019827999174594879,-0.069136001169681549,0.61643397808074951},
    {1181,-0.033560000360012054,-1.2740780115127563,-0.025673000141978264},
    {1182,0.06354299932718277,0.12403500080108643,-1.0776289701461792},
    {1183,0.021933000534772873,0.014952000230550766,-0.71023499965667725},
    {1184,-0.078424997627735138,0.62033998966217041,0.033610999584197998},
    {1185,0.014390000142157078,-0.36324599385261536,0.17308300733566284},
    {1186,-0.067309997975826263,0.52374100685119629,0.012799999676644802},
    {1187,0.1304749995470047,-0.17122499644756317,1.1235200166702271},
    {1188,-0.0462459996342659,-1.1908329725265503,0.17425599694252014},
    {1189,-0.02984200045466423,0.83930599689483643,-0.18064199388027191},
    {1190,-0.00038099999073892832,0.35532799363136292,-0.23842300474643707},
    {1191,-0.02237899973988533,-0.87943899631500244,-0.00078399997437372804},
    {1192,-0.0015569999814033508,-0.14253300428390503,0.25876200199127197},
    {1193,0.012013000436127186,-0.29015499353408813,0.26051101088523865},
    {1194,0.024384999647736549,-0.031438998878002167,0.58695900440216064},
    {1195,-0.04718099907040596,0.69430100917816162,-0.21816100180149078},
    {1196,-0.024893999099731445,-0.64599299430847168,0.15611599385738373},
    {1197,0.021944999694824219,-0.027742000296711922,-1.1346880197525024},
    {1198,0.18809899687767029,-0.010076000355184078,1.2429029941558838},
    {1199,-0.077872000634670258,0.85008001327514648,-0.19015499949455261},
    {1200,-0.048769000917673111,-2.076308012008667,0.12179400026798248},
    {1201,-0.017115000635385513,-0.85687297582626343,0.0078760003671050072},
    {1202,-0.0027499999850988388,0.3864549994468689,-0.11391499638557434},
    {1203,-0.09879399836063385,-1.7233899831771851,-0.056063000112771988},
    {1204,-0.021936999633908272,0.54749399423599243,-0.042481999844312668},
    {1205,0.061096999794244766,-0.038945000618696213,-1.0807880163192749},
    {1206,-0.024563999846577644,0.5831109881401062,-0.00097599998116493225},
    {1207,0.033752001821994781,-0.013795999810099602,-0.84730297327041626},
    {1208,0.038199000060558319,0.15114299952983856,-0.79473400115966797},
    {1209,-0.020117999985814095,0.51579099893569946,-0.21445399522781372},
    {1210,0.024734999984502792,-0.022105000913143158,0.42917698621749878},
    {1211,-0.02435700036585331,-0.86201298236846924,-0.0036760000512003899},
    {1212,-0.026442000642418861,-0.45397499203681946,0.22462800145149231},
    {1213,-0.0034429999068379402,0.13073000311851501,-0.38622701168060303},
    {1214,0.10701700299978256,0.13158600032329559,-0.79306900501251221},
    {1215,0.045152999460697174,-0.25296801328659058,0.40672400593757629},
    {1216,0.044349998235702515,0.022613000124692917,0.79618102312088013},
    {1217,0.0010839999886229634,-0.39158400893211365,0.11639100313186646},
    {1218,0.071433000266551971,0.08246699720621109,1.2530590295791626},
    {1219,0.035838000476360321,-0.1820330023765564,0.77078700065612793},
    {1220,-0.02083900012075901,-0.61744397878646851,0.1589139997959137},
    {1221,0.42525801062583923,-0.04897800087928772,-1.8422030210494995},
    {1222,0.011408000253140926,0.17918199300765991,-0.1538349986076355},
    {1223,-0.015364999882876873,-0.84016501903533936,-0.001028000027872622},
    {1224,-0.015212000347673893,-0.18995699286460876,0.17130999267101288},
    {1225,-0.018972000107169151,-0.79541999101638794,0.0066800001077353954},
    {1226,-0.0033330000005662441,-0.23530800640583038,0.24730099737644196},
    {1227,0.093248002231121063,-0.054758001118898392,-1.8324300050735474},
    {1228,-0.012555000372231007,0.26385200023651123,-0.38526400923728943},
    {1229,-0.027070000767707825,-0.66929799318313599,0.020340999588370323},
    {1230,-0.023677000775933266,0.67265301942825317,-0.01434400025755167},
    {1231,-0.014275000430643559,0.30186399817466736,-0.28514400124549866},
    {1232,0.028096999973058701,0.14766000211238861,-1.4078520536422729},
    {1233,0.050840001553297043,-0.18613600730895996,0.799530029296875},
    {1234,0.011505999602377415,0.19118399918079376,-0.08503500372171402},
    {1235,-0.014661000110208988,0.45239299535751343,-0.22205199301242828},
    {1236,0.22842499613761902,0.13488399982452393,-1.2894610166549683},
    {1237,0.11106900125741959,-0.20753799378871918,0.54561597108840942},
    {1238,0.0032450000289827585,0.32053700089454651,-0.16403500735759735},
    {1239,0.085309997200965881,-0.20210500061511993,0.53296798467636108},
    {1240,0.022048000246286392,0.15698599815368652,-0.17014099657535553},
    {1241,-0.015676999464631081,-0.6286349892616272,0.040761999785900116},
    {1242,0.33112901449203491,0.16609300673007965,-1.0326379537582397},
    {1243,0.0088470000773668289,-0.25076198577880859,0.31660598516464233},
    {1244,0.046080000698566437,0.15352100133895874,-1.6333500146865845},
    {1245,-0.037703000009059906,0.56873798370361328,-0.20102599263191223},
    {1246,-0.081808999180793762,0.57124799489974976,-0.67438799142837524},
    {1247,0.21761199831962585,-0.38610199093818665,0.90343999862670898},
    {1248,0.014878000132739544,0.22241599857807159,-1.2779350280761719},
    {1249,0.052434999495744705,-0.28690400719642639,0.75742298364639282},
    {1250,0.0091429995372891426,-0.64880400896072388,0.22268800437450409},
    {1251,0.0079169999808073044,-0.29253599047660828,0.31030198931694031},
    {1252,-0.026084000244736671,0.45532700419425964,-0.38500601053237915},
    {1253,-0.0029400000348687172,-0.51264399290084839,0.2743229866027832},
    {1254,0.057130001485347748,0.015788000077009201,-1.2133100032806396},
    {1255,-0.0061309998854994774,0.39174601435661316,-0.30866798758506775},
    {1256,-0.040405001491308212,1.1901949644088745,-0.20347100496292114},
    {1257,-0.02029700018465519,-0.68239498138427734,0.20458699762821198},
    {1258,-0.017188999801874161,-0.84939897060394287,0.038433000445365906},
    {1259,-0.024215999990701675,-1.1039420366287231,0.15975099802017212},
    {1260,0.056869000196456909,-0.19595299661159515,1.1806850433349609},
    {1261,0.00036199999158270657,-0.40847799181938171,0.32938599586486816},
    {1262,0.0099790003150701523,-0.29673001170158386,0.41547900438308716},
    {1263,-0.052625000476837158,-1.3069299459457397,0.17862600088119507},
    {1264,-0.013748999685049057,0.2366580069065094,-0.44536599516868591},
    {1265,-0.030517000705003738,0.29018300771713257,-0.1121010035276413},
    {1266,-0.30037501454353333,-2.4237680435180664,-0.042830999940633774},
    {1267,-0.035990998148918152,0.88206499814987183,-0.047012999653816223},
    {1268,-0.055112000554800034,0.80119001865386963,-0.20490999519824982},
    {1269,0.033762000501155853,0.14617599546909332,-1.1349489688873291},
    {1270,-0.0082710003480315208,-0.81604897975921631,0.018988000229001045},
    {1271,-0.0054399999789893627,-0.70980900526046753,0.22343699634075165},
    {1272,0.0031059999018907547,-0.72808599472045898,0.040224999189376831},
    {1273,0.053651999682188034,0.17170900106430054,-1.1163710355758667},
    {1274,-0.12541399896144867,2.7680370807647705,-0.1461150050163269},
    {1275,0.092542000114917755,0.11609800159931183,-3.9635529518127441},
    {1276,0.038513999432325363,-0.0076399999670684338,-0.98780900239944458},
    {1277,-0.0020200000144541264,0.23059999942779541,-0.74970299005508423},
    {1278,0.0097599998116493225,-0.31137999892234802,0.3028779923915863},
    {1279,0.024095000699162483,-0.049529999494552612,0.5269010066986084},
    {1280,-0.017982000485062599,-1.1610640287399292,-0.0057000000961124897},
    {1281,-0.01055500004440546,-0.27189099788665771,0.23597699403762817},
    {1282,-0.0072889998555183411,-0.5421910285949707,0.08191400021314621},
    {1283,0.023939000442624092,0.17975799739360809,-0.67049497365951538},
    {1284,-0.018365999683737755,0.62664300203323364,-0.20970100164413452},
    {1285,0.015715999528765678,0.24193699657917023,-1.0444309711456299},
    {1286,-0.048804000020027161,-0.94060599803924561,-0.003751999931409955},
    {1287,0.006713000126183033,-0.075432002544403076,0.61575299501419067},
    {1288,0.0097770001739263535,0.039285000413656235,-0.84810298681259155},
    {1289,0.014744999818503857,0.16968999803066254,-0.50906401872634888},
    {1290,0.097079001367092133,-0.033103000372648239,-1.2706379890441895},
    {1291,0.048285998404026031,0.094329997897148132,2.7203190326690674},
    {1292,0.0097810002043843269,-0.39533400535583496,0.15363800525665283},
    {1293,-0.039893999695777893,-0.22767400741577148,0.13913999497890472},
    {1294,0.022848000749945641,-0.27391999959945679,0.3419950008392334},
    {1295,0.0067179999314248562,-0.10874299705028534,0.48125401139259338},
    {1296,0.059599999338388443,-0.049522001296281815,-2.0117089748382568},
    {1297,0.0069340001791715622,0.15037499368190765,-0.11271899938583374},
    {1298,0.01575700007379055,-0.020885000005364418,-1.1651979684829712},
    {1299,-0.049690000712871552,-0.80213499069213867,0.14372299611568451},
    {1300,0.052347000688314438,-0.2083670049905777,0.6167759895324707},
    {1301,0.022430999204516411,0.20305900275707245,-0.7532619833946228},
    {1302,0.041142001748085022,-0.18118199706077576,1.0033359527587891},
    {1303,-0.021632000803947449,0.49998998641967773,-0.034662999212741852},
    {1304,-0.082808002829551697,1.1711900234222412,-0.18433600664138794},
    {1305,0.0085060000419616699,-0.063225001096725464,0.29024899005889893},
    {1306,0.078905001282691956,-0.23274500668048859,0.5969579815864563},
    {1307,-0.090207003057003021,-0.82211899757385254,0.17772200703620911},
    {1308,-0.029269000515341759,0.60860699415206909,-0.21468900144100189},
    {1309,0.0069499998353421688,-0.042665999382734299,0.60512101650238037},
    {1310,-0.0080629996955394745,-1.1508270502090454,-0.027286000549793243},
    {1311,0.019595999270677567,-0.0091880001127719879,0.56857800483703613},
    {1312,-0.014884999953210354,0.37658798694610596,-0.27149501442909241},
    {1313,0.025217000395059586,-0.099991001188755035,0.24664700031280518},
    {1314,-0.015855999663472176,0.66826701164245605,-0.20614700019359589},
    {1315,0.029441000893712044,0.15832200646400452,-0.760608971118927},
    {1316,-0.0085279997438192368,0.38212299346923828,-0.25407800078392029},
    {1317,0.024421999230980873,0.15105099976062775,-0.28752899169921875},
    {1318,-0.033886998891830444,-0.68002802133560181,0.034327000379562378},
    {1319,-0.0020810000132769346,0.2541390061378479,-0.26859098672866821},
    {1320,0.030358999967575073,-0.030842000618577003,-1.1476809978485107},
    {1321,0.0040210001170635223,-0.35253798961639404,0.29868099093437195},
    {1322,0.027681000530719757,-0.038148999214172363,-1.3262039422988892},
    {1323,0.0079039996489882469,-0.023737000301480293,0.70503002405166626},
    {1324,0.044031001627445221,0.10674899816513062,-0.4526120126247406},
    {1325,-0.032370999455451965,0.46674901247024536,-0.061546999961137772},
    {1326,0.0209330003708601,-0.28447899222373962,0.43845599889755249},
    {1327,0.025227999314665794,-0.022537000477313995,0.70389097929000854},
    {1328,0.0065520000644028187,-0.32554900646209717,0.24023699760437012},
    {1329,-0.058557998389005661,-1.2227720022201538,0.11668799817562103},
    {1330,0.03189999982714653,-0.019305000081658363,-1.0973169803619385},
    {1331,-0.030445000156760216,0.65582501888275146,0.075090996921062469},
    {1332,0.014933000318706036,-0.52155798673629761,0.11523099988698959},
    {1333,-0.049008000642061234,-0.78303998708724976,0.16657200455665588},
    {1334,0.083158999681472778,-0.0026879999786615372,-0.85282301902770996},
    {1335,0.023902999237179756,-0.051010999828577042,0.41999098658561707},
    {1336,0.016428999602794647,0.019232999533414841,-0.65049099922180176},
    {1337,-0.011838000267744064,-0.62409800291061401,0.15411199629306793},
    {1338,-0.00016799999866634607,0.17589199542999268,-0.34338700771331787},
    {1339,0.019193999469280243,0.043418999761343002,0.79069197177886963},
    {1340,-0.01003200002014637,0.45648899674415588,-0.22494800388813019},
    {1341,-0.014004000462591648,0.33570998907089233,-0.0048799999058246613},
    {1342,-0.10319899767637253,-2.3378000259399414,-0.058933001011610031},
    {1343,-0.095697000622749329,-0.66153901815414429,0.20098599791526794},
    {1344,-0.041480999439954758,0.4593920111656189,-0.22314099967479706},
    {1345,0.0024099999573081732,-0.26898598670959473,0.24922999739646912},
    {1346,0.10724999755620956,-0.18640199303627014,0.72769802808761597},
    {1347,0.0031870000530034304,-0.024608999490737915,0.28643900156021118},
    {1348,0.029167000204324722,-0.034683000296354294,-1.1162580251693726},
    {1349,0.01128700003027916,0.0063760001212358475,0.66632097959518433},
    {1350,-0.012001000344753265,0.42420101165771484,-0.262798011302948},
    {1351,-0.012695999816060066,-0.021957000717520714,0.18936799466609955},
    {1352,0.024597000330686569,-0.034963998943567276,-1.0989320278167725},
    {1353,0.045953001827001572,0.11109799891710281,-2.9306049346923828},
    {1354,-0.027241000905632973,0.29101699590682983,-0.27407899498939514},
    {1355,0.040063999593257904,0.11877900362014771,-0.62801802158355713},
    {1356,0.023055000230669975,0.14813800156116486,-0.37007498741149902},
    {1357,-0.023737000301480293,-0.53724801540374756,0.19358199834823608},
    {1358,0.077522002160549164,-0.060194000601768494,-1.9489669799804688},
    {1359,-0.013345000334084034,-0.45229598879814148,0.18741500377655029},
    {1360,-0.021719999611377716,1.2144249677658081,-0.15365800261497498},
    {1361,-0.071474999189376831,-2.3047130107879639,0.10999900102615356},
    {1362,-0.0054999999701976776,-0.71855199337005615,0.020100999623537064},
    {1363,0.026740999892354012,0.073545001447200775,0.98786002397537231},
    {1364,-0.039407998323440552,-1.2227380275726318,-0.04350699856877327},
    {1365,0.025888999924063683,0.13409300148487091,-1.1770780086517334},
    {1366,0.048925001174211502,-0.030810000374913216,-0.93479502201080322},
    {1367,0.036892998963594437,0.13333700597286224,-1.4998290538787842},
    {1368,0.078929997980594635,-0.14538800716400146,1.5631790161132812},
    {1369,0.029006000608205795,0.1938370019197464,-0.67642802000045776},
    {1370,0.0063089998438954353,-0.37465399503707886,0.1085750013589859},
    {1371,-0.065830998122692108,0.81059402227401733,0.030201999470591545},
    {1372,-0.06896500289440155,0.83772599697113037,-0.17140999436378479},
    {1373,-0.11669100075960159,-0.94647198915481567,0.13123199343681335},
    {1374,-0.001306000049225986,0.046007998287677765,-0.52011597156524658},
    {1375,-0.044558998197317123,-1.9423669576644897,0.13200700283050537},
    {1376,0.051033001393079758,-0.21480999886989594,0.48673900961875916},
    {1377,-0.031578000634908676,0.59989798069000244,0.0079159997403621674},
    {1378,0.021020000800490379,-0.22069500386714935,0.54046201705932617},
    {1379,-0.13824200630187988,0.62957501411437988,-0.021712999790906906},
    {1380,0.052228998392820358,-0.23360900580883026,0.4976080060005188},
    {1381,0.025884000584483147,0.18041999638080597,-0.22039200365543365},
    {1382,-0.012138999998569489,-0.69731897115707397,0.01571200042963028},
    {1383,-0.024237999692559242,0.34593299031257629,0.071469999849796295},
    {1384,-0.025272000581026077,-0.87583297491073608,-0.0098240002989768982},
    {1385,0.012597000226378441,0.23649999499320984,-0.28731200098991394},
    {1386,0.05733099952340126,-0.061530999839305878,-2.2326040267944336},
    {1387,0.016671000048518181,-0.19850100576877594,0.40810701251029968},
    {1388,-0.022818999364972115,0.96487599611282349,-0.202456995844841},
    {1389,3.7000001611886546e-05,-0.058908998966217041,0.27055400609970093},
    {1390,-0.0076700001955032349,-0.4531710147857666,0.089628003537654877},
    {1391,0.094085998833179474,0.1160459965467453,-1.0951169729232788},
    {1392,-0.0622670017182827,1.8096530437469482,-0.14773200452327728},
    {1393,0.017416000366210938,0.23068200051784515,-0.42417600750923157},
    {1394,-0.02206600084900856,0.49270299077033997,-0.2063090056180954},
    {1395,-0.01040400005877018,0.60924297571182251,0.028130000457167625},
    {1396,-0.0093670003116130829,0.40171200037002563,-0.21681700646877289},
    {1397,-0.029039999470114708,-0.84876501560211182,0.14246800541877747},
    {1398,-0.021061999723315239,-0.79198300838470459,-0.012595999985933304},
    {1399,-0.037000998854637146,-0.67488902807235718,0.12830400466918945},
    {1400,0.010735999792814255,0.036779999732971191,-0.6339300274848938},
    {1401,0.16367599368095398,0.1380389928817749,-0.47189000248908997},
    {1402,0.094917997717857361,-0.13855700194835663,1.9492419958114624},
    {1403,0.035261999815702438,0.13721899688243866,-2.1186530590057373},
    {1404,0.01281100045889616,-0.20008100569248199,0.49507799744606018},
    {1405,0.13904400169849396,-0.46581199765205383,0.76431602239608765},
    {1406,0.011916999705135822,-0.94398999214172363,0.39726299047470093},
    {1407,-0.010006999596953392,0.32718798518180847,-0.6336740255355835},
    {1408,-0.0060479999519884586,0.27427899837493896,-0.57446998357772827},
    {1409,-0.0012489999644458294,0.2362930029630661,-0.68593502044677734},
    {1410,0.032382000237703323,-0.57630199193954468,0.27492699027061462},
    {1411,-0.013957999646663666,-0.61061501502990723,0.24541600048542023},
    {1412,0.0011159999994561076,-0.56539100408554077,0.27179300785064697},
    {1413,2.7000000045518391e-05,-0.80235999822616577,0.11509100347757339},
    {1414,-0.0002570000069681555,-0.81205898523330688,0.23844699561595917},
    {1415,0.0040460000745952129,0.13909600675106049,-0.6616320013999939},
    {1416,0.014356000348925591,-0.16485199332237244,0.41901698708534241},
    {1417,-0.055374998599290848,1.4425870180130005,-0.18820199370384216},
    {1418,0.093594998121261597,0.13548299670219421,-0.91636097431182861},
    {1419,0.026624999940395355,-0.3374829888343811,0.39233601093292236},
    {1420,0.0037469998933374882,-0.11615400016307831,0.44399300217628479},
    {1421,-0.03188600018620491,-0.9949830174446106,0.0016120000509545207},
    {1422,-0.022600000724196434,-0.48067399859428406,0.170073002576828},
    {1423,0.025202000513672829,0.035580001771450043,-0.80215400457382202},
    {1424,-0.031036999076604843,-1.0895340442657471,0.18081900477409363},
    {1425,-0.026475999504327774,0.95671200752258301,-0.21049399673938751},
    {1426,-0.01385399978607893,-1.0370320081710815,0.22166700661182404},
    {1427,-0.062925003468990326,0.90199398994445801,-0.19085299968719482},
    {1428,-0.04475099965929985,-1.0119110345840454,0.14691199362277985},
    {1429,-0.020428000018000603,0.61624497175216675,-0.23552699387073517},
    {1430,-0.0080329999327659607,-0.083279997110366821,0.21728700399398804},
    {1431,0.0087280003353953362,0.065458998084068298,-0.60318702459335327},
    {1432,-0.027202000841498375,-0.93447399139404297,0.15270000696182251},
    {1433,-0.016471000388264656,-0.84177100658416748,0.013332000002264977},
    {1434,-0.013744000345468521,0.60567200183868408,-0.092021003365516663},
    {1435,0.029164999723434448,-0.028114000335335732,-1.4014569520950317},
    {1436,0.037457000464200974,0.13080599904060364,-0.49382498860359192},
    {1437,-0.025070000439882278,-1.1289390325546265,-0.014600000344216824},
    {1438,-0.063812002539634705,0.75871598720550537,-0.0018200000049546361},
    {1439,-0.0093900002539157867,0.29936400055885315,-0.29487800598144531},
    {1440,-0.00076000002445653081,0.019725000485777855,0.19993899762630463},
    {1441,-0.021740999072790146,-0.85247898101806641,0.049169998615980148},
    {1442,-0.017869999632239342,-0.059985999017953873,0.15222500264644623},
    {1443,-0.024831000715494156,0.35603401064872742,-0.26259899139404297},
    {1444,0.15715500712394714,0.000155999994603917,1.0428730249404907},
    {1445,0.069026999175548553,-0.033006999641656876,-1.1796669960021973},
    {1446,-0.011021999642252922,0.58987700939178467,-0.057647999376058578},
    {1447,-0.0138349998742342,0.59502798318862915,-0.24418599903583527},
    {1448,-0.030941000208258629,-1.1723799705505371,0.16907000541687012},
    {1449,0.021258000284433365,-0.018900999799370766,-1.0684759616851807},
    {1450,0.093079999089241028,0.16305600106716156,-1.3375270366668701},
    {1451,0.029635999351739883,-0.22524799406528473,0.45400100946426392},
    {1452,-0.00012199999764561653,0.27409100532531738,-0.37371399998664856},
    {1453,-0.042098000645637512,-0.75828802585601807,0.01713700033724308},
    {1454,-0.022505000233650208,-0.22759300470352173,0.23698699474334717},
    {1455,-0.012862999923527241,0.19252400100231171,-0.32127100229263306},
    {1456,0.027860000729560852,0.16723699867725372,-1.0209059715270996},
    {1457,-0.027807999402284622,1.2824759483337402,-0.17225299775600433},
    {1458,-0.0061630001291632652,-0.54072898626327515,0.23885700106620789},
    {1459,-0.02043600007891655,0.63355398178100586,-0.21090599894523621},
    {1460,-0.012307999655604362,-0.49778199195861816,0.1740259975194931},
    {1461,-0.040493998676538467,-1.1848740577697754,-0.033890999853610992},
    {1462,0.029657000675797462,0.021740999072790146,1.006991982460022},
    {1463,0.006837999913841486,0.029217999428510666,-0.59906297922134399},
    {1464,0.016164999455213547,-0.21000799536705017,0.37637299299240112},
    {1465,0.050193000584840775,0.0025319999549537897,-0.71668201684951782},
    {1466,0.0019680000841617584,-0.21921400725841522,0.32298699021339417},
    {1467,0.024979999288916588,-0.009684000164270401,-0.77572900056838989},
    {1468,-0.015809999778866768,0.44637501239776611,-0.061760000884532928},
    {1469,0.037206999957561493,-0.20495399832725525,0.57722198963165283},
    {1470,-0.079264998435974121,-0.76745402812957764,0.12550400197505951},
    {1471,-0.017152000218629837,-1.4121830463409424,-0.051704000681638718},
    {1472,0.032740000635385513,0.193340003490448,-0.63633698225021362},
    {1473,-0.11756999790668488,0.84325402975082397,-0.18018600344657898},
    {1474,0.12057200074195862,0.12530000507831573,-2.1213600635528564},
    {1475,0.0042779999785125256,-0.46604400873184204,0.089643999934196472},
    {1476,-0.072544999420642853,0.5182650089263916,0.016823999583721161},
    {1477,0.17710599303245544,-0.030910000205039978,-1.1046639680862427},
    {1478,0.0084229996427893639,0.24445800483226776,-0.38613098859786987},
    {1479,-0.013035000301897526,0.98004400730133057,-0.17016500234603882},
    {1480,0.018912000581622124,0.20248499512672424,-0.38545900583267212},
    {1481,0.021447999402880669,-0.25717198848724365,0.35181200504302979},
    {1482,0.063357003033161163,0.16994799673557281,-0.91383802890777588},
    {1483,-0.032435998320579529,-0.85681599378585815,-0.021680999547243118},
    {1484,-0.023564999923110008,0.56115597486495972,-0.00022400000307243317},
    {1485,0.018789000809192657,-0.2545979917049408,0.34512901306152344},
    {1486,0.031042000278830528,0.0075719999149441719,0.34800198674201965},
    {1487,-0.011226999573409557,-0.60219800472259521,0.04281499981880188},
    {1488,-0.01284599956125021,0.42020401358604431,-0.053801000118255615},
    {1489,-0.012791999615728855,0.22724500298500061,-0.32398000359535217},
    {1490,0.068651996552944183,0.093532003462314606,10},
    {1491,0.0052789999172091484,-0.26926299929618835,0.33303201198577881},
    {1492,-0.03877900168299675,-0.72365301847457886,0.17806500196456909},
    {1493,0.0061820000410079956,-0.35119399428367615,0.16586300730705261},
    {1494,0.1751520037651062,0.11623100191354752,-1.5419290065765381},
    {1495,0.11627999693155289,-0.0091479998081922531,-0.99842602014541626},
    {1496,-0.022964000701904297,0.20565399527549744,0.015432000160217285},
    {1497,-0.051410000771284103,0.58072400093078613,-0.20118400454521179},
    {1498,0.22474199533462524,0.018728999421000481,1.0829299688339233},
    {1499,0.0094860000535845757,-0.3317129909992218,0.19902999699115753},
    {1500,-0.11846300214529037,1.3711010217666626,0.068926997482776642},
    {1501,0.037810999900102615,-0.00093600002583116293,-0.83996999263763428},
    {1502,0.022202000021934509,-0.011963999830186367,0.36673998832702637},
    {1503,-0.036366000771522522,0.37866500020027161,-0.27714800834655762},
    {1504,-0.13184699416160583,-2.7481179237365723,0.10666900128126144},
    {1505,-0.041655998677015305,0.47524300217628479,-0.23249800503253937},
    {1506,-0.033151999115943909,-0.57929402589797974,0.17434400320053101},
    {1507,0.015769999474287033,-0.011284000240266323,-0.83701401948928833},
    {1508,-0.03936300054192543,0.34821599721908569,-0.1745540052652359},
    {1509,-0.067849002778530121,1.4225699901580811,-0.14765599370002747},
    {1510,-0.026775000616908073,0.23947000503540039,0.013271999545395374},
    {1511,0.039919000118970871,-0.008999999612569809,-0.75938898324966431},
    {1512,0.10065600275993347,-0.018685000017285347,0.76245301961898804},
    {1513,-0.081022001802921295,-0.90439099073410034,-0.008588000200688839},
    {1514,-0.021258000284433365,-0.21319599449634552,0.21919700503349304},
    {1515,-0.010630999691784382,0.19598099589347839,-0.35768100619316101},
    {1516,0.00081300002057105303,-0.092794999480247498,0.26145899295806885},
    {1517,0.0034650000743567944,-0.55336099863052368,0.027386000379920006},
    {1518,0.018835999071598053,0.18446099758148193,-0.66934299468994141},
    {1519,-0.025631999596953392,1.9382879734039307,-0.14708900451660156},
    {1520,-0.0040939999744296074,-0.26451599597930908,0.20733200013637543},
    {1521,-0.00089199998183175921,-0.5503159761428833,0.050374999642372131},
    {1522,-0.049518000334501266,-2.5615389347076416,0.13141700625419617},
    {1523,0.011680999770760536,-0.248198002576828,0.39982700347900391},
    {1524,0.034563999623060226,0.16178800165653229,-0.71418899297714233},
    {1525,-0.0082909995689988136,0.22180099785327911,-0.29181700944900513},
    {1526,-0.0223580002784729,0.31044098734855652,-0.0027280000504106283},
    {1527,-0.030801000073552132,-0.95672702789306641,-0.0083400001749396324},
    {1528,0.043779000639915466,0.12556900084018707,-1.175961971282959},
    {1529,0.043046001344919205,-0.058876998722553253,-1.8568470478057861},
    {1530,0.027188999578356743,0.042858000844717026,0.39036700129508972},
    {1531,0.00941499974578619,-0.043567001819610596,-1.1094470024108887},
    {1532,0.094311997294425964,0.040256999433040619,0.98442298173904419},
    {1533,0.17025099694728851,0.029510000720620155,-0.69509297609329224},
    {1534,-0.047148000448942184,1.033856987953186,0.067602001130580902},
    {1535,0.11186300218105316,-0.068682998418807983,-2.4985830783843994},
    {1536,-0.014353999868035316,-0.59481900930404663,0.15001699328422546},
    {1537,0.03402400016784668,-0.064823001623153687,-2.1382639408111572},
    {1538,0.021601999178528786,0.055309999734163284,0.78292900323867798},
    {1539,0.021771999076008797,-0.0071279997937381268,-0.72148102521896362},
    {1540,0.082416996359825134,0.14609499275684357,-1.3636670112609863},
    {1541,0.084671996533870697,-0.1778469979763031,0.72857701778411865},
    {1542,-0.055128000676631927,-0.59402400255203247,0.19357800483703613},
    {1543,-0.064823001623153687,-1.0783840417861938,-0.040734000504016876},
    {1544,-0.022769000381231308,0.77900201082229614,0.0034960000775754452},
    {1545,0.054756000638008118,-0.065683998167514801,-1.8188409805297852},
    {1546,-8.9000001025851816e-05,-0.017891999334096909,0.20768299698829651},
    {1547,0.098361998796463013,-0.055946998298168182,-1.4153920412063599},
    {1548,-0.0070930002257227898,0.34135299921035767,-0.12089899927377701},
    {1549,0.05027800053358078,-0.26286700367927551,0.25797298550605774},
    {1550,-0.0057870000600814819,-0.13178600370883942,0.17350199818611145},
    {1551,0.01397399976849556,0.028518000617623329,-0.61152201890945435},
    {1552,0.021449999883770943,0.02618199959397316,0.30306598544120789},
    {1553,-0.029214000329375267,0.44940599799156189,-0.22803099453449249},
    {1554,0.00048099999548867345,-0.19879999756813049,0.20744499564170837},
    {1555,0.0017109999898821115,-0.54037201404571533,0.067865997552871704},
    {1556,0.0086660003289580345,-0.013128000311553478,0.5229790210723877},
    {1557,0.063657999038696289,0.068299002945423126,-0.4923509955406189},
    {1558,-0.027968000620603561,0.6818389892578125,0.078781001269817352},
    {1559,0.04895399883389473,-0.2062239944934845,0.50388097763061523},
    {1560,-0.029312999919056892,0.71284699440002441,-0.58230698108673096},
    {1561,0.12415099889039993,-0.36863499879837036,0.60067200660705566},
    {1562,0.0079349996522068977,-0.86008298397064209,0.21724699437618256},
    {1563,0.030365999788045883,-0.27186998724937439,0.61247897148132324},
    {1564,0.025218000635504723,-0.34748300909996033,0.50427699089050293},
    {1565,0.010014000348746777,-0.31898999214172363,0.41376799345016479},
    {1566,-0.016775000840425491,-0.69048100709915161,0.094830997288227081},
    {1567,-0.0026950000319629908,-0.20829799771308899,0.23737199604511261},
    {1568,0.042257998138666153,-0.49366700649261475,0.18170599639415741},
    {1569,-0.04850500077009201,1.3429640531539917,0.039769001305103302},
    {1570,0.028992999345064163,0.04649600014090538,-0.81643497943878174},
    {1571,-0.040089000016450882,-0.71197801828384399,0.22553899884223938},
    {1572,-0.041021998971700668,1.0057929754257202,-0.19690200686454773},
    {1573,0.011838000267744064,-0.012600000016391277,0.80767101049423218},
    {1574,-0.021328000351786613,-0.82023900747299194,0.020524999126791954},
    {1575,-0.02390499971807003,0.54210501909255981,-0.07476700097322464},
    {1576,0.018008999526500702,-0.33827701210975647,0.42358601093292236},
    {1577,-0.043614000082015991,-1.1983489990234375,0.15566200017929077},
    {1578,-0.009244999848306179,-0.89029997587203979,0.011003999970853329},
    {1579,0.047485001385211945,0.1666409969329834,-0.90764498710632324},
    {1580,-0.014233999885618687,0.62695199251174927,-0.25791200995445251},
    {1581,0.0038010000716894865,-0.28229999542236328,0.26624599099159241},
    {1582,0.0034330000635236502,-0.63771998882293701,0.098422996699810028},
    {1583,-0.029221000149846077,-0.76769900321960449,0.2263450026512146},
    {1584,-0.0064949998632073402,0.45600101351737976,-0.26528900861740112},
    {1585,-0.030034000054001808,-0.76551097631454468,0.14009299874305725},
    {1586,0.0078360000625252724,0.046755999326705933,-0.72356200218200684},
    {1587,0.0088550001382827759,-0.049141999334096909,0.51472699642181396},
    {1588,0.095973998308181763,-0.020068999379873276,-1.0850950479507446},
    {1589,-0.03287699818611145,-0.95875298976898193,0.14543600380420685},
    {1590,-0.013384000398218632,-0.70013600587844849,0.029157999902963638},
    {1591,0.015235999599099159,-0.28235700726509094,0.25367999076843262},
    {1592,0.012054000049829483,-0.25303399562835693,0.46526700258255005},
    {1593,-0.076295003294944763,-0.69915801286697388,0.13217200338840485},
    {1594,-0.012040000408887863,0.45894598960876465,-0.23856499791145325},
    {1595,0.021916000172495842,0.18268600106239319,-0.61629700660705566},
    {1596,-0.0027330000884830952,-0.63257902860641479,0.034219000488519669},
    {1597,-0.048652000725269318,-1.0297729969024658,0.17386500537395477},
    {1598,-0.010463999584317207,0.34757301211357117,-0.2746410071849823},
    {1599,-0.0066550001502037048,-0.28980299830436707,0.24037900567054749},
    {1600,0.0085469996556639671,-0.44340500235557556,0.14267399907112122},
    {1601,0.019913999363780022,0.1774040013551712,-0.24096299707889557},
    {1602,0.022012999281287193,-0.010812000371515751,-0.94690799713134766},
    {1603,-0.052179001271724701,1.6547499895095825,0.096487000584602356},
    {1604,0.01969899982213974,-0.0067560002207756042,-0.86311501264572144},
    {1605,0.023040000349283218,-0.002351999981328845,0.3853130042552948},
    {1606,-0.015038000419735909,-0.61905699968338013,0.031077999621629715},
    {1607,-0.049956001341342926,0.70657497644424438,0.047880999743938446},
    {1608,-0.069269999861717224,0.39212900400161743,-0.23848000168800354},
    {1609,0.0047399997711181641,-0.024309000000357628,0.25386300683021545},
    {1610,-0.033923998475074768,0.46930399537086487,-0.23321899771690369},
    {1611,-0.016231000423431396,0.32319200038909912,-0.20545600354671478},
    {1612,-0.050193000584840775,-1.2277870178222656,-0.040798000991344452},
    {1613,0.056944001466035843,0.045184001326560974,0.60197502374649048},
    {1614,0.040936999022960663,-0.1677280068397522,0.89819300174713135},
    {1615,-0.0030839999672025442,0.33716198801994324,-0.27240800857543945},
    {1616,-0.032600000500679016,-0.85446500778198242,0.019664999097585678},
    {1617,0.09848099946975708,0.054742000997066498,0.63827300071716309},
    {1618,-0.038185000419616699,0.5227469801902771,-0.23384800553321838},
    {1619,-0.045917000621557236,0.6282920241355896,0.032859001308679581},
    {1620,-0.11955499649047852,-0.6157270073890686,0.034680001437664032},
    {1621,-0.12044399976730347,-0.84380000829696655,0.16530700027942657},
    {1622,0.070619001984596252,-0.0632610023021698,-1.9863929748535156},
    {1623,0.008488999679684639,-0.17663399875164032,0.38011199235916138},
    {1624,0.022710999473929405,-0.027605999261140823,-0.91921401023864746},
    {1625,0.00049700000090524554,-0.24293200671672821,0.22878900170326233},
    {1626,0.034651998430490494,-0.23705999553203583,0.54010999202728271},
    {1627,-0.0044700000435113907,0.39078998565673828,-0.12693800032138824},
    {1628,0.023643000051379204,-0.26663699746131897,0.32312598824501038},
    {1629,0.01281300000846386,0.1754080057144165,-0.60787999629974365},
    {1630,-0.011250999756157398,-1.085258960723877,-0.028046000748872757},
    {1631,-0.041535001248121262,0.71887397766113281,0.027982000261545181},
    {1632,-0.093470998108386993,-1.1906319856643677,-0.044810999184846878},
    {1633,-0.027249999344348907,0.62942498922348022,0.009503999724984169},
    {1634,-0.021759999915957451,1.3233649730682373,-0.1502700001001358},
    {1635,-0.0096890004351735115,-0.33947101235389709,0.1708579957485199},
    {1636,0.069395996630191803,-0.2565779983997345,0.47652098536491394},
    {1637,0.031208999454975128,0.14154000580310822,-0.34942001104354858},
    {1638,-0.049727000296115875,-1.1675560474395752,-0.040757998824119568},
    {1639,-0.020301999524235725,-0.39486399292945862,0.15814900398254395},
    {1640,-0.015367000363767147,0.49300000071525574,-0.20092099905014038},
    {1641,-0.050735000520944595,1.8736059665679932,0.086730003356933594},
    {1642,-0.020726000890135765,-0.88938397169113159,-0.0073199998587369919},
    {1643,-0.030993999913334846,-1.1664899587631226,0.14274600148200989},
    {1644,-0.0044269999489188194,-0.66815102100372314,0.0044120000675320625},
    {1645,-0.045743998140096664,-0.4795520007610321,0.15121999382972717},
    {1646,0.016698999330401421,0.12048599869012833,-0.45235899090766907},
    {1647,0.0032210000790655613,-0.077615000307559967,0.27846598625183105},
    {1648,0.024434000253677368,-0.1998710036277771,0.67253702878952026},
    {1649,-0.079677999019622803,0.92222398519515991,0.092557996511459351},
    {1650,0.044530000537633896,-0.26690500974655151,0.33320501446723938},
    {1651,-0.12528300285339355,-0.54253101348876953,0.1397629976272583},
    {1652,0.017971999943256378,0.018219999969005585,-0.68048501014709473},
    {1653,0.019184000790119171,-0.012583999894559383,0.54126697778701782},
    {1654,0.040024001151323318,-0.17638799548149109,0.78810399770736694},
    {1655,0.013558999635279179,0.20737600326538086,-0.47744300961494446},
    {1656,0.016220999881625175,0.023076999932527542,-0.61182099580764771},
    {1657,0.011229000054299831,-0.01772800087928772,0.41764199733734131},
    {1658,0.039193000644445419,-0.18948499858379364,0.74019300937652588},
    {1659,-0.0095539996400475502,0.40947100520133972,-0.13508899509906769},
    {1660,0.027878999710083008,-0.20350700616836548,0.61625397205352783},
    {1661,-0.023600999265909195,-1.6967060565948486,0.14633199572563171},
    {1662,0.026930000633001328,-0.03040199913084507,-1.0909470319747925},
    {1663,0.0002899999963119626,-0.20076000690460205,0.22314099967479706},
    {1664,-0.041124999523162842,-0.45242199301719666,0.057392001152038574},
    {1665,0.0066789998672902584,0.23824900388717651,-0.21262100338935852},
    {1666,0.047864999622106552,-0.18194800615310669,0.61918401718139648},
    {1667,-0.0031679999083280563,-0.27393200993537903,0.25017300248146057},
    {1668,-0.0086230002343654633,-0.46280300617218018,0.04239799827337265},
    {1669,-0.0074350000359117985,0.41796800494194031,-0.0017079999670386314},
    {1670,-0.0018769999733194709,0.14602300524711609,-0.337211012840271},
    {1671,-0.086226001381874084,0.75143402814865112,0.010711999610066414},
    {1672,0.046833999454975128,-0.19119599461555481,0.48414900898933411},
    {1673,-9.2000002041459084e-05,0.35220399498939514,-0.17333300411701202},
    {1674,-0.016343999654054642,-0.64397698640823364,0.0090680001303553581},
    {1675,0.045703999698162079,0.018216000869870186,0.31970798969268799},
    {1676,-0.027382999658584595,1.0564049482345581,-0.17276400327682495},
    {1677,-0.027602000162005424,0.2971549928188324,-0.0094600003212690353},
    {1678,0.0076939999125897884,-0.21660299599170685,0.4738520085811615},
    {1679,-0.00070500001311302185,0.24048799276351929,-0.2677600085735321},
    {1680,0.11054199934005737,-0.033539000898599625,-1.0233880281448364},
    {1681,0.068765997886657715,-0.0043239998631179333,0.57153397798538208},
    {1682,0.0017999999690800905,0.077574998140335083,-0.42092698812484741},
    {1683,0.19232000410556793,0.082021996378898621,2.8810169696807861},
    {1684,0.15742099285125732,-0.13708199560642242,2.0890059471130371},
    {1685,-0.049387000501155853,-1.8610910177230835,0.14332099258899689},
    {1686,0.05192900076508522,-0.18737000226974487,0.5423160195350647},
    {1687,0.04996500164270401,0.14175300300121307,-1.5625779628753662},
    {1688,-0.042633000761270523,1.6059479713439941,-0.14712899923324585},
    {1689,-0.037553999572992325,-0.80974900722503662,0.13256999850273132},
    {1690,-0.037174999713897705,-1.3945020437240601,-0.057055000215768814},
    {1691,0.013945999555289745,0.033427000045776367,0.57474797964096069},
    {1692,-0.00044800000614486635,-0.55327498912811279,0.021952999755740166},
    {1693,0.031993001699447632,0.020340999588370323,0.37459200620651245},
    {1694,-0.0042799999937415123,0.4442870020866394,-0.22999699413776398},
    {1695,0.009855000302195549,0.18315799534320831,-0.40964999794960022},
    {1696,0.093356996774673462,-0.063661001622676849,-1.6929290294647217},
    {1697,0.017209999263286591,0.20153899490833282,-0.46061098575592041},
    {1698,0.0084319999441504478,-0.32003998756408691,0.15312199294567108},
    {1699,-0.014054999686777592,0.86882400512695312,0.032575000077486038},
    {1700,-0.0077180000953376293,0.6368669867515564,-0.18425500392913818},
    {1701,0.028005000203847885,0.17357499897480011,-0.47883599996566772},
    {1702,-0.018884999677538872,0.24101600050926208,-0.26547598838806152},
    {1703,-0.018585000187158585,0.54232501983642578,0.053633000701665878},
    {1704,-0.036437001079320908,2.3908898830413818,-0.13634699583053589},
    {1705,0.032455001026391983,0.15910699963569641,-0.67581498622894287},
    {1706,0.0597819983959198,-0.0023479999508708715,-0.73053699731826782},
    {1707,0.0098209995776414871,-0.11444099992513657,0.30570301413536072},
    {1708,-0.035163998603820801,-1.0511469841003418,-0.033103000372648239},
    {1709,0.0027429999317973852,-0.20135399699211121,0.32754099369049072},
    {1710,0.0081059997901320457,-0.21383500099182129,0.43362098932266235},
    {1711,0.0889429971575737,0.10940899699926376,-4.7609338760375977},
    {1712,-0.030054999515414238,-1.7169300317764282,-0.060919001698493958},
    {1713,-0.021734999492764473,0.64778900146484375,-0.032830998301506042},
    {1714,0.037648998200893402,-0.010060000233352184,-0.76569098234176636},
    {1715,0.002718999981880188,0.19888900220394135,-0.082479000091552734},
    {1716,-0.01054800022393465,-0.86613601446151733,-0.025986000895500183},
    {1717,0.12966300547122955,0.13911999762058258,-2.2271950244903564},
    {1718,-0.017676999792456627,0.33967700600624084,-0.23989599943161011},
    {1719,-0.077051997184753418,-2.5017969608306885,0.12841999530792236},
    {1720,-0.019230000674724579,0.50641202926635742,-0.19751599431037903},
    {1721,-0.051222998648881912,-2.9333369731903076,0.13858500123023987},
    {1722,0.0020830000285059214,-0.60043597221374512,0.029718000441789627},
    {1723,0.025418000295758247,0.33915799856185913,-0.14392000436782837},
    {1724,-0.023905999958515167,-1.1082680225372314,-0.047377001494169235},
    {1725,-0.0063740001060068607,0.44533699750900269,-0.067052997648715973},
    {1726,-0.037698999047279358,-1.0406579971313477,-0.041790001094341278},
    {1727,0.21655100584030151,0.033863000571727753,0.82017302513122559},
    {1728,-0.013400999829173088,0.52903497219085693,-0.19133000075817108},
    {1729,0.071268998086452484,-0.53631198406219482,0.60715299844741821},
    {1730,0.05611100047826767,-0.50141602754592896,0.43976101279258728},
    {1731,0.040463998913764954,-0.32922199368476868,0.54834699630737305},
    {1732,0.063155002892017365,-0.31701698899269104,0.46152999997138977},
    {1733,0.010320999659597874,0.10694999992847443,-0.98243898153305054},
    {1734,0.062606997787952423,-0.14329700171947479,0.71095001697540283},
    {1735,-0.039416000247001648,0.94380199909210205,-0.21572099626064301},
    {1736,-0.0053960001096129417,-0.54611998796463013,0.25303798913955688},
    {1737,0.10773199796676636,0.012496000155806541,-1.0809199810028076},
    {1738,0.016982000321149826,-0.31536400318145752,0.51239997148513794},
    {1739,0.031216999515891075,-0.0045199999585747719,-1.2443480491638184},
    {1740,-0.023106999695301056,-0.76492899656295776,0.20640599727630615},
    {1741,-0.011203999631106853,0.24092699587345123,-0.35142099857330322},
    {1742,-0.004747999832034111,-0.097007997334003448,0.20638099312782288},
    {1743,-0.017358999699354172,-0.79020297527313232,0.021852999925613403},
    {1744,0.018851999193429947,-0.10394600033760071,0.54844200611114502},
    {1745,0.0072249998338520527,-0.40409401059150696,0.26763799786567688},
    {1746,0.018915999680757523,0.20508000254631042,-1.0206340551376343},
    {1747,0.031156999990344048,0.0012400000123307109,-0.87293499708175659},
    {1748,0.020951999351382256,-0.005555999930948019,0.8035619854927063},
    {1749,0.011291000060737133,-0.36478400230407715,0.22767899930477142},
    {1750,-0.05701100081205368,-1.429561972618103,0.14322000741958618},
    {1751,0.072194002568721771,-0.041850000619888306,-1.9111829996109009},
    {1752,-0.019874000921845436,0.26425498723983765,-0.32617700099945068},
    {1753,-0.016692999750375748,-0.83907800912857056,0.00040799999260343611},
    {1754,-0.039834998548030853,-0.48858499526977539,0.16436100006103516},
    {1755,0.027009999379515648,-0.18862499296665192,0.83419400453567505},
    {1756,-0.0039420002140104771,0.23231500387191772,-0.072360001504421234},
    {1757,0.022833000868558884,-0.035884000360965729,-1.1549400091171265},
    {1758,-0.068888001143932343,-1.7837309837341309,0.1515900045633316},
    {1759,0.043097000569105148,-0.21608099341392517,0.50624102354049683},
    {1760,0.0086239995434880257,-0.1779559999704361,0.28957900404930115},
    {1761,0.014561000280082226,-0.011408000253140926,-0.89402002096176147},
    {1762,-0.011501000262796879,0.30171999335289001,-0.043659001588821411},
    {1763,-0.10971499979496002,-0.95147097110748291,-0.019973000511527061},
    {1764,0.045228000730276108,0.033110998570919037,0.96619802713394165},
    {1765,-0.027047999203205109,0.97963601350784302,-0.17261900007724762},
    {1766,0.018030999228358269,-0.02080100029706955,0.27385899424552917},
    {1767,0.0505249984562397,-0.056802999228239059,-1.7775089740753174},
    {1768,-0.029923999682068825,0.65329200029373169,-0.023537000641226768},
    {1769,0.038058001548051834,0.026317000389099121,-0.70665699243545532},
    {1770,0.18563899397850037,-0.0056039998307824135,0.32873699069023132},
    {1771,-0.0040670000016689301,0.34204798936843872,-0.30171599984169006},
    {1772,0.010108999907970428,-0.0073600001633167267,0.57981598377227783},
    {1773,-0.011567000299692154,-0.52722197771072388,0.046447999775409698},
    {1774,-0.0065649999305605888,-0.58529102802276611,0.19101899862289429},
    {1775,0.010582000017166138,0.021073000505566597,-0.68892598152160645},
    {1776,-0.020304000005125999,-0.36400699615478516,0.15338799357414246},
    {1777,0.0023529999889433384,0.036164000630378723,-0.59825098514556885},
    {1778,-0.0014690000098198652,-0.14707699418067932,0.37507998943328857},
    {1779,0.0086449999362230301,-0.21708500385284424,0.51936799287796021},
    {1780,-0.024326000362634659,-1.08467698097229,0.14084799587726593},
    {1781,0.074418999254703522,-0.15513800084590912,1.1822769641876221},
    {1782,0.01707799918949604,0.044231001287698746,0.91561102867126465},
    {1783,-0.024577999487519264,-1.5504100322723389,-0.054745998233556747},
    {1784,0.030205000191926956,0.16662800312042236,-1.0001239776611328},
    {1785,0.012136000208556652,-0.77079099416732788,-0.0048639997839927673},
    {1786,0.086717002093791962,0.11061699688434601,-1.6857999563217163},
    {1787,-0.042309001088142395,1.1075930595397949,-0.1543859988451004},
    {1788,-0.0026420000940561295,0.27451899647712708,-0.18456199765205383},
    {1789,-0.056662000715732574,-0.8062559962272644,-0.016928000375628471},
    {1790,0.023475000634789467,0.14187699556350708,-0.2550089955329895},
    {1791,-0.020803000777959824,0.19826300442218781,-0.31171199679374695},
    {1792,0.007259999867528677,-0.05059099942445755,0.41923800110816956},
    {1793,0.34160000085830688,-0.16674900054931641,0.92748600244522095},
    {1794,0.0062029999680817127,-0.12625899910926819,0.40445300936698914},
    {1795,0.032692000269889832,-0.032634999603033066,-0.98939800262451172},
    {1796,0.00021100000594742596,-0.064534001052379608,0.25473698973655701},
    {1797,0.00072100001852959394,-0.3661859929561615,0.11973100155591965},
    {1798,0.054490998387336731,0.12073499709367752,-1.0291390419006348},
    {1799,-0.010141000151634216,-0.52177202701568604,0.033734999597072601},
    {1800,-0.01881599985063076,0.65181797742843628,0.0013399999588727951},
    {1801,-0.0053480002097785473,0.17370699346065521,-0.34132000803947449},
    {1802,-0.010847000405192375,-0.19699899852275848,0.15045499801635742},
    {1803,-0.049926001578569412,-0.50888502597808838,0.030762000009417534},
    {1804,0.012160000391304493,-0.069251999258995056,0.18745499849319458},
    {1805,-0.0022189998999238014,-0.40849098563194275,0.079954996705055237},
    {1806,0.0031580000650137663,-0.21124599874019623,0.22366400063037872},
    {1807,0.0041439998894929886,-0.49900299310684204,0.06291700154542923},
    {1808,-0.0073730000294744968,-0.20553299784660339,0.22096699476242065},
    {1809,0.051812000572681427,0.18096800148487091,-0.43495801091194153},
    {1810,0.018340000882744789,0.015200000256299973,0.37991699576377869},
    {1811,0.17490799725055695,-0.20920799672603607,0.4001300036907196},
    {1812,0.05399399995803833,0.24751600623130798,-0.26712900400161743},
    {1813,-0.32033199071884155,-1.9094380140304565,-0.066960997879505157},
    {1814,-0.027060000225901604,-0.71371299028396606,0.1590459942817688},
    {1815,0.077463999390602112,-0.16970199346542358,0.77552998065948486},
    {1816,0.023771999403834343,0.19021899998188019,-0.60162097215652466},
    {1817,0.011501000262796879,0.0077039999887347221,-0.61730301380157471},
    {1818,0.03261600062251091,0.17159199714660645,-0.70978200435638428},
    {1819,-0.044383000582456589,-2.2606229782104492,-0.073276996612548828},
    {1820,-0.058476001024246216,2.4087750911712646,0.083091996610164642},
    {1821,0.019303999841213226,-0.27082300186157227,0.27369999885559082},
    {1822,-0.044705998152494431,0.31355598568916321,-0.062492001801729202},
    {1823,-0.060334999114274979,-1.4515119791030884,-0.058761000633239746},
    {1824,0.011667000129818916,-0.018084999173879623,0.50479698181152344},
    {1825,0.028009999543428421,-0.23302899301052094,0.3070870041847229},
    {1826,0.065397001802921295,0.14135900139808655,-0.50010901689529419},
    {1827,0.0096239997074007988,-0.22054600715637207,0.39191201329231262},
    {1828,0.0025510000996291637,-0.11381500214338303,0.20032300055027008},
    {1829,0.031847000122070312,0.025476999580860138,-0.53326398134231567},
    {1830,0.033055000007152557,0.17807699739933014,-0.62793898582458496},
    {1831,0.047600999474525452,-0.14747899770736694,1.4204180240631104},
    {1832,-0.019571999087929726,-0.52693498134613037,0.15838600695133209},
    {1833,-0.054730001837015152,0.882315993309021,-0.16627800464630127},
    {1834,-0.022686000913381577,-0.48386898636817932,0.15000100433826447},
    {1835,0.10713200271129608,-0.21336199343204498,0.42333900928497314},
    {1836,-0.036380000412464142,-0.074198000133037567,0.14589400589466095},
    {1837,0.013935999944806099,-0.24911600351333618,0.26771199703216553},
    {1838,0.02099199965596199,0.0087959999218583107,0.43064999580383301},
    {1839,0.049118999391794205,-0.17591999471187592,0.69282901287078857},
    {1840,0.036315999925136566,0.13145299255847931,-0.33597299456596375},
    {1841,0.041228000074625015,-0.045692000538110733,-1.351593017578125},
    {1842,0.015672000125050545,0.17544099688529968,-0.06055000051856041},
    {1843,-0.016286000609397888,-1.1308189630508423,-0.039533000439405441},
    {1844,-0.0030229999683797359,-0.2245430052280426,0.23628099262714386},
    {1845,-0.13786299526691437,0.45376899838447571,-0.21098700165748596},
    {1846,-0.009676000103354454,-0.15105099976062775,0.20781700313091278},
    {1847,-0.024839999154210091,-0.68350297212600708,-0.0080040004104375839},
    {1848,-0.13964399695396423,0.65011298656463623,0.046544000506401062},
    {1849,-0.08215399831533432,0.44887199997901917,-0.23591999709606171},
    {1850,0.0038449999410659075,-0.088173002004623413,0.27346798777580261},
    {1851,-0.0066579999402165413,-0.46866598725318909,0.077001996338367462},
    {1852,-0.015898000448942184,0.29268398880958557,-0.02194100059568882},
    {1853,-0.050946000963449478,-1.2093789577484131,-0.042109999805688858},
    {1854,0.016837999224662781,-0.04559599980711937,0.50180697441101074},
    {1855,0.015918999910354614,-0.26904299855232239,0.26516300439834595},
    {1856,0.0036309999413788319,-0.13046100735664368,0.31807100772857666},
    {1857,-0.086144998669624329,1.9443659782409668,-0.13978299498558044},
    {1858,0.033140998333692551,0.15266799926757812,-0.030866000801324844},
    {1859,-0.0039679999463260174,-0.71202301979064941,-0.013844000175595284},
    {1860,-0.024008000269532204,0.92007797956466675,0.046723999083042145},
    {1861,0.0087320003658533096,-0.22567300498485565,0.31931799650192261},
    {1862,-0.027786999940872192,-0.72337102890014648,0.17018599808216095},
    {1863,-0.19455300271511078,1.2461860179901123,-0.14736199378967285},
    {1864,-0.10869699716567993,-1.4465179443359375,0.12145300209522247},
    {1865,-0.019494999200105667,-0.78153097629547119,-0.023732999339699745},
    {1866,0.0030650000553578138,-0.85471397638320923,0.16686999797821045},
    {1867,0.059193998575210571,-0.14853699505329132,1.1273469924926758},
    {1868,-0.054207999259233475,0.54726999998092651,0.035523999482393265},
    {1869,-0.03932499885559082,0.36642599105834961,-0.20543999969959259},
    {1870,0.082278996706008911,-0.03500799834728241,0.53994202613830566},
    {1871,-0.0074479999020695686,-0.61537498235702515,-0.0035319998860359192},
    {1872,0.0073770000599324703,-0.065591000020503998,0.41961398720741272},
    {1873,0.0070779998786747456,-0.34129500389099121,0.12536799907684326},
    {1874,-0.015581999905407429,-0.30240398645401001,0.21511000394821167},
    {1875,-0.0027399999089539051,0.076553001999855042,-0.41060501337051392},
    {1876,-0.070600003004074097,-0.97356200218200684,0.11241800338029861},
    {1877,-0.011706000193953514,0.18560700118541718,-0.29755198955535889},
    {1878,0.00071499997284263372,-0.059650000184774399,0.24824699759483337},
    {1879,-0.036866001784801483,0.32751700282096863,-0.23059600591659546},
    {1880,-0.032526999711990356,-0.29320299625396729,0.15427699685096741},
    {1881,-0.074813999235630035,-1.2143570184707642,-0.052244000136852264},
    {1882,0.0414699986577034,0.13062499463558197,-2.3274369239807129},
    {1883,-0.028880000114440918,-0.66074597835540771,-0.0090960003435611725},
    {1884,0.046381998807191849,0.16630199551582336,-0.66949498653411865},
    {1885,0.25424998998641968,-0.054641999304294586,-1.2676080465316772},
    {1886,0.0024000001139938831,0.2027679979801178,0.014667999930679798},
    {1887,-0.082805998623371124,-0.7871360182762146,-0.024468999356031418},
    {1888,-0.01143800001591444,0.28623399138450623,-0.030894000083208084},
    {1889,-0.12913399934768677,1.7292929887771606,-0.1429390013217926},
    {1890,0.038552999496459961,0.019232999533414841,0.37732601165771484},
    {1891,0.10191400349140167,-0.074533998966217041,-3.3868899345397949},
    {1892,-0.019068000838160515,0.31814101338386536,0.01926100067794323},
    {1893,-0.060775000602006912,0.76936298608779907,-0.17644000053405762},
    {1894,0.024679999798536301,0.18396499752998352,-0.30868801474571228},
    {1895,0.02675900049507618,-0.23454900085926056,0.33056598901748657},
    {1896,0.014969999901950359,0.17213599383831024,-0.18248899281024933},
    {1897,0.026142999529838562,-0.046463999897241592,-1.1318379640579224},
    {1898,-0.037512000650167465,0.80404001474380493,0.069660000503063202},
    {1899,-0.0053229997865855694,-0.8188440203666687,-0.018224999308586121},
    {1900,0.017813000828027725,0.14957800507545471,-0.18667200207710266},
    {1901,-0.03401000052690506,-0.72852301597595215,-0.016615999862551689},
    {1902,-0.015953000634908676,0.56944000720977783,0.013832000084221363},
    {1903,0.019743999466300011,0.040525000542402267,-0.41773399710655212},
    {1904,-0.10374800115823746,-1.9825149774551392,0.11960200220346451},
    {1905,-0.019285000860691071,0.50230598449707031,-0.19745899736881256},
    {1906,-0.012780000455677509,0.40195000171661377,-0.026957999914884567},
    {1907,-0.016352999955415726,-0.76608800888061523,-0.024209000170230865},
    {1908,-0.12763699889183044,0.86578500270843506,0.064205996692180634},
    {1909,0.019068999215960503,-0.55929797887802124,-0.0016880000475794077},
    {1910,0.032480999827384949,0.04072200134396553,0.48925098776817322},
    {1911,0.0094849998131394386,-0.19231900572776794,0.51139700412750244},
    {1912,0.0050470000132918358,0.18706800043582916,-0.16113600134849548},
    {1913,0.041267998516559601,-0.048817999660968781,-1.1326299905776978},
    {1914,-0.076358996331691742,1.4169390201568604,0.087319999933242798},
    {1915,-0.072834998369216919,1.3189860582351685,-0.14819100499153137},
    {1916,0.059576999396085739,0.048376999795436859,0.85611802339553833},
    {1917,0.020263999700546265,-0.210440993309021,0.33858999609947205},
    {1918,-0.080301001667976379,-1.246440052986145,0.11857099831104279},
    {1919,-0.017835000529885292,0.25782299041748047,-0.24564799666404724},
    {1920,0.01143100019544363,0.2294979989528656,-0.29497599601745605},
    {1921,-0.025541000068187714,-0.86252999305725098,-0.00070400000549852848},
    {1922,-0.00076899997657164931,0.31511399149894714,-0.14349000155925751},
    {1923,-0.014453999698162079,0.25148499011993408,-0.28232899308204651},
    {1924,0.0086730001494288445,0.26601400971412659,-0.28190800547599792},
    {1925,0.054708998650312424,-0.54144299030303955,0.61043000221252441},
    {1926,-0.10838799923658371,0.717399001121521,-0.41196098923683167},
    {1927,0.022996999323368073,-0.58269798755645752,0.29645600914955139},
    {1928,0.0027540000155568123,-0.74243897199630737,0.14183300733566284},
    {1929,-0.0021520000882446766,0.17879900336265564,-0.68548601865768433},
    {1930,-0.022559000179171562,-1.0775549411773682,0.12388999760150909},
    {1931,0.083025000989437103,0.024500999599695206,-1.0251879692077637},
    {1932,-0.0066740000620484352,-0.45283100008964539,0.21230199933052063},
    {1933,0.076485000550746918,-0.26972699165344238,0.48580199480056763},
    {1934,0.0054910001344978809,-0.48871201276779175,0.31616398692131042},
    {1935,-0.010414999909698963,0.41512900590896606,-0.30044800043106079},
    {1936,0.027607999742031097,0.16203799843788147,-0.99868500232696533},
    {1937,-0.023272000253200531,-1.1024399995803833,0.021124999970197678},
    {1938,-0.055619999766349792,0.65033102035522461,-0.027938000857830048},
    {1939,-0.040631998330354691,0.42117300629615784,-0.26763799786567688},
    {1940,-0.0073560001328587532,0.35277798771858215,-0.37854000926017761},
    {1941,0.017007000744342804,-0.29189500212669373,0.41053798794746399},
    {1942,-0.03703400120139122,-1.3216309547424316,0.12966500222682953},
    {1943,-0.019633000716567039,-0.87702298164367676,0.0010799999581649899},
    {1944,-0.02354699932038784,0.26106101274490356,-0.21481400728225708},
    {1945,-0.043352998793125153,-0.99089699983596802,-0.0099560003727674484},
    {1946,-0.022183999419212341,0.6345440149307251,-0.056547001004219055},
    {1947,0.016530999913811684,0.024664999917149544,-0.73326802253723145},
    {1948,-0.032744001597166061,-0.56297200918197632,0.16640299558639526},
    {1949,0.071415998041629791,-0.00030000001424923539,-0.93286401033401489},
    {1950,0.00080999999772757292,-0.09538000077009201,0.25184699892997742},
    {1951,-0.008409000001847744,-0.6549680233001709,0.067300997674465179},
    {1952,-0.017254000529646873,-0.46492999792098999,0.16070899367332458},
    {1953,-0.018641000613570213,-1.0594010353088379,-0.019617000594735146},
    {1954,-0.0091979997232556343,0.50716197490692139,-0.1533920019865036},
    {1955,0.01853800006210804,-0.30498200654983521,0.73506200313568115},
    {1956,-0.050335001200437546,-1.1140480041503906,0.18000100553035736},
    {1957,-0.023529000580310822,-0.86907899379730225,-0.01245999988168478},
    {1958,-0.027100000530481339,0.65942901372909546,-0.03532399982213974},
    {1959,0.0065879998728632927,-0.22953400015830994,0.42425099015235901},
    {1960,0.023360000923275948,0.18356199562549591,-0.98587298393249512},
    {1961,0.012946999631822109,-0.33147400617599487,0.21323199570178986},
    {1962,-0.0066559999249875546,-0.11951400339603424,0.29752799868583679},
    {1963,-0.022570999339222908,0.38499400019645691,-0.24434499442577362},
    {1964,-0.06381399929523468,-0.89383500814437866,0.14217500388622284},
    {1965,-0.049945000559091568,0.53864401578903198,-0.20485299825668335},
    {1966,0.0068319998681545258,-0.056678999215364456,0.39970999956130981},
    {1967,-0.055835999548435211,-1.52394700050354,-0.051183000206947327},
    {1968,0.31957000494003296,0.074574001133441925,1.2447799444198608},
    {1969,0.080955997109413147,-0.19665500521659851,0.59889698028564453},
    {1970,-0.014911999925971031,-0.640205979347229,0.15807600319385529},
    {1971,0.046709001064300537,0.085239000618457794,-0.4548720121383667},
    {1972,0.0060539999976754189,-0.43184000253677368,0.22452600300312042},
    {1973,-0.034375999122858047,0.4020250141620636,-0.23903599381446838},
    {1974,-0.03492400050163269,0.52870100736618042,0.039709001779556274},
    {1975,0.0030030000489205122,-0.38754299283027649,0.14192600548267365},
    {1976,-0.014132999815046787,0.87528401613235474,0.085507996380329132},
    {1977,-0.006794000044465065,-1.1649219989776611,-0.033943001180887222},
    {1978,-0.052886001765727997,1.09306800365448,0.051187001168727875},
    {1979,-0.002107999986037612,0.13696199655532837,-0.33849999308586121},
    {1980,0.018353000283241272,0.13661600649356842,-0.40777799487113953},
    {1981,0.012671999633312225,-0.014936000108718872,-0.81707501411437988},
    {1982,0.012924999929964542,0.17625099420547485,-0.32491698861122131},
    {1983,-0.017921000719070435,-0.52745401859283447,0.044443000108003616},
    {1984,0.0019160000374540687,-0.10978599637746811,0.22067500650882721},
    {1985,-0.014697999693453312,0.39067798852920532,-0.22224999964237213},
    {1986,-0.014972999691963196,-0.25450900197029114,0.17790000140666962},
    {1987,0.014636999927461147,-0.02512500062584877,-0.87121301889419556},
    {1988,-0.010974000208079815,0.79082798957824707,0.020121000707149506},
    {1989,-0.0091599998995661736,-0.47906899452209473,0.052232000976800919},
    {1990,0.0046179997734725475,-0.17244599759578705,0.34527799487113953},
    {1991,0.023476999253034592,0.0037760001141577959,-0.65333700180053711},
    {1992,0.031766999512910843,0.016364000737667084,0.58723700046539307},
    {1993,-0.018419999629259109,0.19993899762630463,-0.32056498527526855},
    {1994,0.019543999806046486,0.1845020055770874,-0.23793600499629974},
    {1995,0.41159498691558838,-0.060382001101970673,-1.6072119474411011},
    {1996,-0.041595999151468277,-0.32756200432777405,0.15058000385761261},
    {1997,-0.010335999540984631,-0.6239439845085144,0.013112000189721584},
    {1998,0.012392999604344368,-0.033114999532699585,0.55579900741577148},
    {1999,-0.0087270000949501991,0.19883200526237488,-0.37635600566864014},
    {2000,0.016295000910758972,0.20373000204563141,-0.42800799012184143},
    {2001,-0.010483999736607075,-0.56847000122070312,0.044199001044034958},
    {2002,-0.012431999668478966,0.74641901254653931,0.043678998947143555},
    {2003,-0.050374999642372131,0.85090100765228271,-0.1777379959821701},
    {2004,0.04954800009727478,0.16784900426864624,-0.29877498745918274},
    {2005,-0.041085001081228256,-1.3302919864654541,-0.049182001501321793},
    {2006,0.0010069999843835831,-0.060538999736309052,0.18483200669288635},
    {2007,-0.050142999738454819,0.76447701454162598,-0.18356999754905701},
    {2008,-0.0087879998609423637,0.22655999660491943,-0.06315699964761734},
    {2009,-0.050170999020338058,-1.5899070501327515,-0.061255000531673431},
    {2010,0.10216099768877029,0.12071800231933594,-1.4120110273361206},
    {2011,-0.014372999779880047,-1.3116970062255859,-0.05193600058555603},
    {2012,0.010281999595463276,-0.0021639999467879534,0.44247201085090637},
    {2013,-0.011814000084996223,0.65378099679946899,-0.18723699450492859},
    {2014,0.072114996612071991,0.071846999228000641,0.81496298313140869},
    {2015,-0.019001999869942665,-0.67427200078964233,-0.00043200000072829425},
    {2016,-0.0046990001574158669,0.33311501145362854,0.055794000625610352},
    {2017,-0.058157000690698624,0.45572298765182495,-0.20305100083351135},
    {2018,0.0011360000353306532,-0.044686999171972275,0.2268189936876297},
    {2019,-0.049414999783039093,0.26694598793983459,-0.26116999983787537},
    {2020,-0.11913800239562988,-0.83017998933792114,0.13248500227928162},
    {2021,-0.018303999677300453,-0.67499202489852905,0.017092000693082809},
    {2022,-0.0079199997708201408,-0.072287000715732574,0.14425800740718842},
    {2023,0.05192599818110466,0.030921999365091324,-0.55860602855682373},
    {2024,0.066724002361297607,0.1366640031337738,-0.2941100001335144},
    {2025,-0.013778000138700008,-0.59443902969360352,0.015300000086426735},
    {2026,-0.017760999500751495,0.40496501326560974,-0.003355999942868948},
    {2027,-0.042234998196363449,-1.0897940397262573,-0.040224999189376831},
    {2028,-0.013524999842047691,0.28921899199485779,-0.25194799900054932},
    {2029,-0.011106000281870365,0.65312802791595459,-0.18053700029850006},
    {2030,-0.12284599989652634,-1.9570649862289429,0.14815400540828705},
    {2031,0.047715999186038971,-0.22875599563121796,0.34233701229095459},
    {2032,0.031817000359296799,0.15976299345493317,-1.0091969966888428},
    {2033,0.0042570000514388084,-0.38881298899650574,0.084210000932216644},
    {2034,-0.061372999101877213,1.7152810096740723,0.059324998408555984},
    {2035,-0.0027030000928789377,-0.38161700963973999,0.085127003490924835},
    {2036,-0.068544000387191772,-3.0925889015197754,0.11788000166416168},
    {2037,0.10372500121593475,-0.13769300282001495,1.900941014289856},
    {2038,0.015799000859260559,-0.062660001218318939,0.25917699933052063},
    {2039,-0.0098040001466870308,-0.56291598081588745,0.043923001736402512},
    {2040,-0.0090229995548725128,0.25287100672721863,-0.041225999593734741},
    {2041,-0.06375499814748764,-2.6178569793701172,-0.07400599867105484},
    {2042,0.038954999297857285,0.059032998979091644,0.85945600271224976},
    {2043,-0.039802998304367065,0.93600499629974365,-0.15639400482177734},
    {2044,0.050301998853683472,0.13725900650024414,-2.5549728870391846},
    {2045,0.046250000596046448,-0.013964000158011913,-0.7102620005607605},
    {2046,0.062196001410484314,0.059526000171899796,1.6509100198745728},
    {2047,-0.064776003360748291,0.71368998289108276,-0.17270000278949738},
    {2048,0.027522999793291092,0.14631600677967072,-0.081428997218608856},
    {2049,0.00039900001138448715,-0.37144500017166138,0.10152699798345566},
    {2050,-0.0043299999088048935,-0.23756299912929535,0.26798400282859802},
    {2051,0.047297000885009766,-0.027682000771164894,-0.84910297393798828},
    {2052,0.012508999556303024,0.18730199337005615,-0.56001102924346924},
    {2053,0.045899000018835068,-0.15601199865341187,0.9707300066947937},
    {2054,0.19853399693965912,0.14895500242710114,-1.1015529632568359},
    {2055,0.01667499914765358,-0.16615299880504608,0.82210999727249146},
    {2056,0.0019829999655485153,-0.071249999105930328,0.28810900449752808},
    {2057,0.022447999566793442,-0.020981000736355782,-0.78416502475738525},
    {2058,-0.013913000002503395,-0.18165799975395203,0.20491799712181091},
    {2059,-0.0077659999951720238,-0.45595899224281311,0.063576996326446533},
    {2060,-0.01320900022983551,0.26632300019264221,-0.17795999348163605},
    {2061,0.049052998423576355,-0.15476800501346588,1.1069979667663574},
    {2062,0.020263999700546265,0.068915002048015594,0.69867497682571411},
    {2063,-0.016828000545501709,0.27607199549674988,-0.25139200687408447},
    {2064,-0.16939499974250793,-3.0767529010772705,0.11617500334978104},
    {2065,-0.11336100101470947,-1.4639229774475098,-0.051447000354528427},
    {2066,-0.077685996890068054,0.88430202007293701,0.043306998908519745},
    {2067,-0.015568000264465809,0.13672499358654022,-0.34505501389503479},
    {2068,-0.066018998622894287,-1.0300110578536987,0.11601399630308151},
    {2069,0.0083699999377131462,0.076429001986980438,-0.44002500176429749},
    {2070,0.035402998328208923,0.11979500204324722,-0.72668302059173584},
    {2071,-0.039051000028848648,0.67375302314758301,-0.18196000158786774},
    {2072,-0.0097899995744228363,0.2126459926366806,0.0367560014128685},
    {2073,-0.023047000169754028,0.44742199778556824,-0.20986700057983398},
    {2074,0.0031169999856501818,0.037544000893831253,0.27808201313018799},
    {2075,0.013136000372469425,-0.19842399656772614,0.54335701465606689},
    {2076,0.014782000333070755,0.13530600070953369,-0.11153600364923477},
    {2077,-0.060139000415802002,0.84039300680160522,-0.16711600124835968},
    {2078,0.05199899896979332,0.17372000217437744,-0.78547602891921997},
    {2079,0.024792000651359558,-0.17739200592041016,0.6675260066986084},
    {2080,-0.012014999985694885,-0.14263699948787689,0.16070500016212463},
    {2081,-0.098655998706817627,1.042976975440979,-0.1577019989490509},
    {2082,0.11758299916982651,0.10955700278282166,-4.4920377731323242},
    {2083,-0.018922999501228333,-0.78543400764465332,0.012984000146389008},
    {2084,-0.028390999883413315,-0.60569900274276733,0.12903499603271484},
    {2085,0.013182999566197395,-0.014415999874472618,-0.73210501670837402},
    {2086,-0.11653000116348267,-2.0442469120025635,0.14053100347518921},
    {2087,-0.0038880000356584787,-0.41861599683761597,0.078704997897148132},
    {2088,0.03122900053858757,0.024632999673485756,0.41870400309562683},
    {2089,0.025198999792337418,-0.17557799816131592,0.64710599184036255},
    {2090,-0.028124000877141953,-0.22005599737167358,0.14121000468730927},
    {2091,0.036499001085758209,-0.068426996469497681,-2.3410849571228027},
    {2092,-0.072292998433113098,1.2898750305175781,0.084875002503395081},
    {2093,-0.041671000421047211,-1.1630970239639282,-0.053752999752759933},
    {2094,0.047703001648187637,0.070101000368595123,0.73676502704620361},
    {2095,0.065793000161647797,-0.17755299806594849,0.69780498743057251},
    {2096,0.013904999941587448,0.21936799585819244,-0.20390799641609192},
    {2097,-0.027730999514460564,0.6186789870262146,-0.1780409961938858},
    {2098,-0.015879999846220016,-0.46484100818634033,0.18828600645065308},
    {2099,0.074128001928329468,-0.12858100235462189,3.2792479991912842},
    {2100,-0.00089000002481043339,-0.30117601156234741,0.2381879985332489},
    {2101,0.017965000122785568,-0.22284999489784241,0.29954001307487488},
    {2102,-0.0025380000006407499,0.25064399838447571,-0.13665600121021271},
    {2103,-0.0090680001303553581,0.29017499089241028,-0.28929701447486877},
    {2104,0.049169998615980148,0.19156399369239807,-0.68328702449798584},
    {2105,-0.030680999159812927,-0.75677001476287842,-0.013279999606311321},
    {2106,0.10017400234937668,0.084453999996185303,1.0888710021972656},
    {2107,0.0031950001139193773,-0.26919400691986084,0.19537900388240814},
    {2108,0.035503000020980835,0.13632300496101379,-0.56917202472686768},
    {2109,0.00045900000259280205,-0.40443998575210571,0.14074799418449402},
    {2110,0.025258999317884445,0.162432000041008,-0.55741798877716064},
    {2111,-0.0051549999043345451,0.31132599711418152,-0.22756099700927734},
    {2112,0.0015869999770075083,-0.2686769962310791,0.1956540048122406},
    {2113,-0.016204999759793282,0.15486499667167664,-0.34057798981666565},
    {2114,-0.029624000191688538,1.1466799974441528,0.090557999908924103},
    {2115,-0.0015930000226944685,-0.71257501840591431,-0.00070400000549852848},
    {2116,-0.054019000381231308,0.4153749942779541,0.027246000245213509},
    {2117,-0.066211000084877014,-1.334009051322937,-0.047352999448776245},
    {2118,0.027940999716520309,0.14446300268173218,-0.51518398523330688},
    {2119,0.028957000002264977,-0.049966000020503998,-1.192903995513916},
    {2120,-0.020424999296665192,0.63881301879882812,0.038141001015901566},
    {2121,0.012416999787092209,-0.21547000110149384,0.49477699398994446},
    {2122,0.043274000287055969,-0.80494397878646851,0.39897298812866211},
    {2123,0.18615500628948212,-0.31655299663543701,0.68877297639846802},
    {2124,0.031860999763011932,-0.64266198873519897,0.25550898909568787},
    {2125,0.014022000133991241,-0.45926600694656372,0.31171199679374695},
    {2126,-0.0063029997982084751,0.46026900410652161,-0.274385005235672},
    {2127,-0.005431000143289566,0.36608600616455078,-0.27205801010131836},
    {2128,0.016822999343276024,0.023476999253034592,-0.88443797826766968},
    {2129,0.026039000600576401,0.1748879998922348,-0.5456470251083374},
    {2130,-0.026720000430941582,-0.96396499872207642,0.023524999618530273},
    {2131,-0.017041999846696854,-0.70848798751831055,0.2146809995174408},
    {2132,0.0059569999575614929,0.073601000010967255,-0.68225598335266113},
    {2133,-0.0028679999522864819,-0.74935001134872437,0.23803399503231049},
    {2134,-0.043774999678134918,0.68323302268981934,-0.2138029932975769},
    {2135,0.051633000373840332,-0.12566499412059784,0.67523801326751709},
    {2136,0.0081780003383755684,0.07068999856710434,-0.80665898323059082},
    {2137,-0.052841998636722565,0.95433902740478516,0.016548000276088715},
    {2138,0.052583999931812286,-0.28414401412010193,0.47129800915718079},
    {2139,-0.012659000232815742,0.38445401191711426,-0.062288001179695129},
    {2140,0.011694000102579594,5.6000000768108293e-05,-1.0173139572143555},
    {2141,-0.02391899935901165,0.84921300411224365,0.0057399999350309372},
    {2142,-0.061673998832702637,-0.92571401596069336,-0.0017679999582469463},
    {2143,-0.0018279999494552612,-0.54372298717498779,0.24932399392127991},
    {2144,0.03525799885392189,-0.0073719997890293598,-0.93963998556137085},
    {2145,-0.018438000231981277,0.7213670015335083,0.010491999797523022},
    {2146,-0.038389001041650772,0.19272600114345551,-0.35832101106643677},
    {2147,0.099720999598503113,0.11354199796915054,-1.6304190158843994},
    {2148,0.084462001919746399,-0.053420998156070709,-1.6981120109558105},
    {2149,0.040270000696182251,-0.10783199965953827,0.51926600933074951},
    {2150,0.058935999870300293,-0.18053700029850006,0.95119798183441162},
    {2151,0.14957000315189362,0.16785299777984619,-1.1591869592666626},
    {2152,0.00069399998756125569,0.20491400361061096,-0.33118200302124023},
    {2153,-0.033369001001119614,0.9346809983253479,-0.0029639999847859144},
    {2154,0.0093759996816515923,0.0037000000011175871,-0.77549797296524048},
    {2155,0.0431939996778965,-0.0022040000185370445,0.74589699506759644},
    {2156,-0.067555002868175507,0.72292101383209229,-0.18404200673103333},
    {2157,-0.31168600916862488,1.0014270544052124,0.03400300070643425},
    {2158,0.029743999242782593,-0.046356000006198883,-1.2781809568405151},
    {2159,0.010737000033259392,0.014812000095844269,0.66649997234344482},
    {2160,-0.02884100005030632,-0.94222599267959595,-0.020796999335289001},
    {2161,-0.0057649998925626278,-0.4354189932346344,0.23386000096797943},
    {2162,0.028410999104380608,-0.17615799605846405,0.85765302181243896},
    {2163,-0.02900799922645092,0.57978099584579468,0.028565999120473862},
    {2164,0.024965999647974968,-0.022729000076651573,-0.96773099899291992},
    {2165,0.01203600037842989,-0.1421470046043396,0.51687997579574585},
    {2166,-0.042514000087976456,0.97273802757263184,-0.18119800090789795},
    {2167,0.010276000015437603,-0.083099998533725739,0.31762799620628357},
    {2168,-0.069191999733448029,-2.0668580532073975,-0.060173999518156052},
    {2169,-0.0046769999898970127,0.44131800532341003,0.023209000006318092},
    {2170,-0.013923999853432178,0.28606700897216797,-0.29152700304985046},
    {2171,-0.015333999879658222,-0.57414501905441284,0.23063300549983978},
    {2172,-0.010239000432193279,0.34479200839996338,-0.26080399751663208},
    {2173,-0.050988998264074326,0.56154102087020874,0.061218999326229095},
    {2174,0.030689999461174011,-0.14772799611091614,1.637848973274231},
    {2175,-0.011223999783396721,0.24006199836730957,-0.44864898920059204},
    {2176,-0.006289999932050705,0.43119499087333679,-0.23808999359607697},
    {2177,0.078590996563434601,0.019865000620484352,0.80853801965713501},
    {2178,-0.010178999975323677,0.1819320023059845,-0.32877799868583679},
    {2179,0.031227000057697296,0.14973899722099304,-1.4180339574813843},
    {2180,0.040196999907493591,-0.19760499894618988,0.58508199453353882},
    {2181,0.016138000413775444,0.00050000002374872565,0.39050000905990601},
    {2182,-0.04551900178194046,1.2646820545196533,-0.15632599592208862},
    {2183,-0.018130000680685043,0.65148502588272095,0.010235999710857868},
    {2184,-0.014001999981701374,-1.0344820022583008,-0.032182998955249786},
    {2185,-0.038816001266241074,-0.47874298691749573,0.16290700435638428},
    {2186,0.031656000763177872,-0.20983399450778961,0.54575902223587036},
    {2187,-0.010839999653398991,0.51898801326751709,-0.015080000273883343},
    {2188,0.012032999657094479,-0.21107600629329681,0.75937002897262573},
    {2189,0.070772998034954071,0.18048800528049469,-0.74048501253128052},
    {2190,0.53139799833297729,-0.14491699635982513,1.5360039472579956},
    {2191,-0.014774000272154808,-0.28153699636459351,0.20407299697399139},
    {2192,-0.0022410000674426556,-0.44876301288604736,0.053989000618457794},
    {2193,0.049968000501394272,0.041514001786708832,0.29417100548744202},
    {2194,-0.047701999545097351,0.39674299955368042,-0.28301799297332764},
    {2195,-0.091311000287532806,2.1994259357452393,0.087964996695518494},
    {2196,0.03807000070810318,-0.2802560031414032,0.25156199932098389},
    {2197,-0.015538999810814857,0.34157499670982361,0.017924999818205833},
    {2198,-0.015445999801158905,0.28680199384689331,-0.25135898590087891},
    {2199,-0.057388000190258026,0.63830000162124634,0.088597998023033142},
    {2200,-0.0059440000914037228,0.079016998410224915,-0.4077489972114563},
    {2201,-0.069968998432159424,-0.44644200801849365,0.17219600081443787},
    {2202,-0.025064999237656593,-0.98270201683044434,-0.035388000309467316},
    {2203,0.017216000705957413,0.227059006690979,-0.80550098419189453},
    {2204,-0.044279001653194427,0.83951997756958008,-0.17429600656032562},
    {2205,0.043988998979330063,0.1155719980597496,-1.9666889905929565},
    {2206,0.015907000750303268,-0.037576001137495041,-1.0311100482940674},
    {2207,-0.092754997313022614,-1.3530019521713257,0.12141299992799759},
    {2208,0.07103700190782547,-0.17684300243854523,0.74485200643539429},
    {2209,0.05776200070977211,0.12835599482059479,-0.44444200396537781},
    {2210,-0.016432000324130058,0.80152702331542969,-0.17491699755191803},
    {2211,0.023939000442624092,0.16144999861717224,-0.12364500015974045},
    {2212,0.012636000290513039,0.15411999821662903,-0.33293798565864563},
    {2213,-0.054347999393939972,-1.8400700092315674,0.1483599990606308},
    {2214,-0.013261999934911728,-0.80838799476623535,-0.027726000174880028},
    {2215,0.0061340001411736012,-0.13785000145435333,0.32858499884605408},
    {2216,0.028991000726819038,-0.025516999885439873,-0.83387202024459839},
    {2217,-0.021986000239849091,-0.73739999532699585,0.17887100577354431},
    {2218,0.0053269998170435429,-0.45449298620223999,0.068791002035140991},
    {2219,0.086047999560832977,0.21008500456809998,-0.37808901071548462},
    {2220,-0.0085549997165799141,0.4013499915599823,-0.21074099838733673},
    {2221,0.0067790001630783081,-0.02164899930357933,0.45421499013900757},
    {2222,-0.0063959998078644276,-0.49818599224090576,0.075907997786998749},
    {2223,0.0089469999074935913,0.1785770058631897,-0.28454899787902832},
    {2224,0.003258999902755022,0.046624999493360519,-0.55206298828125},
    {2225,0.04147699847817421,0.17550499737262726,-0.20703999698162079},
    {2226,-0.0067449999041855335,-0.46392598748207092,0.069303996860980988},
    {2227,0.030564999207854271,0.051734998822212219,0.7555050253868103},
    {2228,-0.0074780001305043697,0.14893899857997894,-0.31906801462173462},
    {2229,0.089088998734951019,0.13738800585269928,-1.137971043586731},
    {2230,0.0073230001144111156,-0.28829199075698853,0.1908860057592392},
    {2231,-0.018205000087618828,-0.30178600549697876,0.16795800626277924},
    {2232,-0.025828000158071518,-0.98137998580932617,-0.019860999658703804},
    {2233,0.10936199873685837,0.048790000379085541,0.53118300437927246},
    {2234,-0.011424999684095383,0.23705999553203583,-0.27925300598144531},
    {2235,-0.057565998286008835,0.47255399823188782,0.065171003341674805},
    {2236,0.10278300195932388,-0.20765100419521332,0.50947701930999756},
    {2237,0.027041999623179436,0.16421200335025787,-1.4508620500564575},
    {2238,-0.013635000213980675,-0.56543898582458496,0.023788999766111374},
    {2239,-0.32158198952674866,-3.5602829456329346,0.11801300197839737},
    {2240,0.20458100736141205,-0.037016000598669052,-1.0225499868392944},
    {2241,-0.070347003638744354,-0.56491899490356445,0.18525199592113495},
    {2242,0.037831000983715057,-0.029901999980211258,-0.82921499013900757},
    {2243,-0.070298001170158386,-0.5317230224609375,0.14430199563503265},
    {2244,0.063221000134944916,-0.2204120010137558,0.4795219898223877},
    {2245,0.036393001675605774,0.14222699403762817,-0.61193901300430298},
    {2246,0.0040099998004734516,-0.34560799598693848,0.11738699674606323},
    {2247,-0.049106001853942871,0.95984101295471191,0.064934998750686646},
    {2248,-0.071583002805709839,1.7385669946670532,-0.14252899587154388},
    {2249,-0.038008999079465866,1.3872820138931274,0.06618800014257431},
    {2250,-0.0031570000573992729,0.053677000105381012,-0.54048001766204834},
    {2251,0.01945899985730648,-0.093620002269744873,0.39131000638008118},
    {2252,0.011293999850749969,0.037223998457193375,-0.5425180196762085},
    {2253,-0.033495001494884491,0.9530789852142334,0.037696998566389084},
    {2254,0.092035003006458282,-0.13488399982452393,2.2897069454193115},
    {2255,0.0037529999390244484,0.22824199497699738,-0.59983700513839722},
    {2256,0.012848000042140484,-0.22005200386047363,0.37221899628639221},
    {2257,-0.14316199719905853,1.2855789661407471,0.047237001359462738},
    {2258,-0.096879996359348297,-3.9550929069519043,-0.072903998196125031},
    {2259,-0.0088459998369216919,0.37674999237060547,-0.046484000980854034},
    {2260,0.015900000929832458,-0.024457000195980072,-0.80034798383712769},
    {2261,0.070372000336647034,0.17019000649452209,-0.63068997859954834},
    {2262,-0.037953998893499374,-0.93667197227478027,-0.041214000433683395},
    {2263,0.51597899198532104,0.13080599904060364,-1.5802290439605713},
    {2264,-0.032843001186847687,-1.1441620588302612,-0.049173999577760696},
    {2265,-0.036357000470161438,0.49606400728225708,-0.034458998590707779},
    {2266,0.0068080001510679722,-0.30997800827026367,0.17054800689220428},
    {2267,-0.016114000231027603,-0.3790459930896759,0.16078999638557434},
    {2268,0.0084530003368854523,-0.18655499815940857,0.56367701292037964},
    {2269,-0.13752399384975433,-0.58989900350570679,0.11749500036239624},
    {2270,0.17688000202178955,-0.15424899756908417,0.92911100387573242},
    {2271,0.0079309996217489243,0.32190701365470886,-0.16392600536346436},
    {2272,0.10971800237894058,-0.15876500308513641,1.0186259746551514},
    {2273,-0.030293000862002373,0.75587302446365356,0.031794998794794083},
    {2274,-0.023118000477552414,-0.88451498746871948,-0.009503999724984169},
    {2275,-0.0030900000128895044,0.23838299512863159,-0.11606200039386749},
    {2276,-0.033392000943422318,-1.8738139867782593,-0.068502999842166901},
    {2277,0.01319000031799078,0.12919899821281433,-0.67512202262878418},
    {2278,0.014661000110208988,-0.024829000234603882,-0.74396800994873047},
    {2279,-0.013248000293970108,0.46820199489593506,-0.024165000766515732},
    {2280,-0.016218999400734901,0.40083798766136169,-0.21255700290203094},
    {2281,-0.029052000492811203,-1.5650019645690918,0.14375899732112885},
    {2282,-0.10153199732303619,-1.9220689535140991,-0.06955999881029129},
    {2283,0.03775399923324585,0.13396799564361572,-2.2639141082763672},
    {2284,-0.28555598855018616,1.0215270519256592,-0.15232199430465698},
    {2285,0.15360699594020844,-0.097409002482891083,0.41662400960922241},
    {2286,-0.0002119999990100041,0.11271899938583374,-0.4165399968624115},
    {2287,-0.020597999915480614,0.60540497303009033,0.062467999756336212},
    {2288,0.0373539999127388,-0.18919000029563904,0.46464699506759644},
    {2289,0.057275000959634781,0.11565300077199936,-1.3213009834289551},
    {2290,0.0051029999740421772,-0.28061500191688538,0.19313399493694305},
    {2291,-0.054644998162984848,0.72428500652313232,0.075447998940944672},
    {2292,0.025349000468850136,-0.19481800496578217,0.46032801270484924},
    {2293,0.024311000481247902,0.15564100444316864,-0.49913901090621948},
    {2294,0.035962000489234924,-0.058573000133037567,-1.5418399572372437},
    {2295,-0.10000699758529663,-1.6100039482116699,0.11450500041246414},
    {2296,0.084435999393463135,-0.061406999826431274,-1.4673349857330322},
    {2297,0.015947999432682991,0.16287900507450104,-0.11026400327682495},
    {2298,0.033824000507593155,-0.17932699620723724,0.57218402624130249},
    {2299,-0.061996001750230789,4.6511812210083008,0.094534002244472504},
    {2300,0.069876998662948608,-0.16985900700092316,0.87028998136520386},
    {2301,-0.027916999533772469,0.91042500734329224,0.05682700127363205},
    {2302,-0.012764000333845615,0.22066700458526611,-0.27769100666046143},
    {2303,0.021662000566720963,-0.89868897199630737,0.29436299204826355},
    {2304,0.10044500231742859,-0.3765920102596283,0.60891002416610718},
    {2305,0.026003999635577202,-0.38128501176834106,0.39217400550842285},
    {2306,0.028441000729799271,-0.1818230003118515,0.58927202224731445},
    {2307,0.038612000644207001,-0.22399599850177765,0.63779997825622559},
    {2308,-0.046594999730587006,0.70812201499938965,-0.14666199684143066},
    {2309,-0.042791999876499176,0.4768039882183075,-0.2923319935798645},
    {2310,0.0037960000336170197,-0.18510299921035767,0.52626699209213257},
    {2311,0.042348999530076981,0.039244998246431351,-0.89197701215744019},
    {2312,0.019598999992012978,-0.23358400166034698,0.44146499037742615},
    {2313,0.00087400001939386129,-0.46063598990440369,0.17689600586891174},
    {2314,-0.0043629999272525311,0.33493199944496155,-0.29893401265144348},
    {2315,0.016973000019788742,-0.16408699750900269,1.5993679761886597},
    {2316,0.036063998937606812,0.22601699829101562,-0.53186100721359253},
    {2317,-0.070864997804164886,0.15220500528812408,-0.41914600133895874},
    {2318,-0.063075996935367584,-1.4874019622802734,0.12953700125217438},
    {2319,0.029670000076293945,-0.19145900011062622,0.98184901475906372},
    {2320,0.037873998284339905,0.13459500670433044,-0.56316298246383667},
    {2321,-0.033289000391960144,-1.0828030109405518,-0.011504000052809715},
    {2322,-0.031608998775482178,-0.59224498271942139,0.13394799828529358},
    {2323,0.0010740000288933516,-0.49185800552368164,0.094446003437042236},
    {2324,-0.071556001901626587,0.59710198640823364,-0.039553001523017883},
    {2325,-0.08117000013589859,-1.1817820072174072,-0.028254000470042229},
    {2326,0.0044860001653432846,-0.61028099060058594,0.22619099915027618},
    {2327,-0.042176000773906708,-1.1435619592666626,-0.029001999646425247},
    {2328,-0.065640002489089966,-1.6470279693603516,0.12810300290584564},
    {2329,0.018188999965786934,-0.31149399280548096,0.25739601254463196},
    {2330,-0.051520001143217087,-0.69206899404525757,0.15270799398422241},
    {2331,-0.047150999307632446,-0.71868300437927246,0.0026879999786615372},
    {2332,0.017488999292254448,0.22371199727058411,-0.5538179874420166},
    {2333,-0.02526400052011013,1.0319819450378418,-0.17496499419212341},
    {2334,-0.040745001286268234,0.44961598515510559,0.03934900090098381},
    {2335,-0.03766699880361557,-0.85475701093673706,-0.012463999912142754},
    {2336,-0.013411000370979309,0.57845598459243774,-0.017467999830842018},
    {2337,-7.8999997640494257e-05,-0.37749201059341431,0.13961799442768097},
    {2338,-0.011415000073611736,-0.2618660032749176,0.23712499439716339},
    {2339,0.037200000137090683,-0.028626000508666039,-1.2945239543914795},
    {2340,0.0034050000831484795,0.20531399548053741,-0.18747499585151672},
    {2341,-0.022483000531792641,0.67027199268341064,-0.19594000279903412},
    {2342,0.023274999111890793,0.17405399680137634,-0.32746300101280212},
    {2343,-0.013917000032961369,-0.83954298496246338,-0.0063760001212358475},
    {2344,0.0075429999269545078,-0.034194998443126678,0.58998197317123413},
    {2345,-0.01153900008648634,0.42142799496650696,-0.2351049929857254},
    {2346,0.052501998841762543,0.069303996860980988,0.73226499557495117},
    {2347,0.052715998142957687,-0.15688100457191467,1.0907289981842041},
    {2348,-0.011726000346243382,-0.70934301614761353,0.16828800737857819},
    {2349,0.095945999026298523,-0.16192899644374847,1.0072519779205322},
    {2350,-0.01587199978530407,0.39008399844169617,-0.053777001798152924},
    {2351,0.034818001091480255,0.017179999500513077,-0.93941801786422729},
    {2352,0.034791998565196991,0.050462998449802399,0.54465699195861816},
    {2353,0.016284000128507614,-0.26981300115585327,0.40365299582481384},
    {2354,-0.044319000095129013,0.84399998188018799,0.032882999628782272},
    {2355,-0.0055689997971057892,0.15309399366378784,-0.3495979905128479},
    {2356,-0.065842002630233765,-0.92711198329925537,0.16800999641418457},
    {2357,-0.073337003588676453,0.51614499092102051,-0.20236000418663025},
    {2358,0.016450000926852226,0.13950599730014801,-0.49301299452781677},
    {2359,-0.009263000451028347,-0.90101999044418335,-0.016116000711917877},
    {2360,0.0059139998629689217,0.1985819935798645,-0.16731299459934235},
    {2361,-0.00084699998842552304,0.094005003571510315,-0.415708988904953},
    {2362,0.20532900094985962,-0.060022000223398209,0.70993602275848389},
    {2363,-0.016883000731468201,0.24392199516296387,-0.30551800131797791},
    {2364,-0.019111000001430511,0.61229902505874634,0.024252999573945999},
    {2365,-0.02596299909055233,0.90764999389648438,-0.16722099483013153},
    {2366,-0.021762000396847725,-0.31384700536727905,0.20134599506855011},
    {2367,-0.024119999259710312,-0.66588401794433594,0.0074559999629855156},
    {2368,0.047129999846220016,0.059533998370170593,0.87804502248764038},
    {2369,-0.045984998345375061,0.80067998170852661,-0.17252300679683685},
    {2370,0.026507999747991562,0.1877409964799881,-0.60850602388381958},
    {2371,-0.048615001142024994,0.58644098043441772,-0.19427700340747833},
    {2372,-0.018562000244855881,-0.25587901473045349,0.16326199471950531},
    {2373,0.012678000144660473,-0.014228000305593014,-0.76738101243972778},
    {2374,-0.0011919999960809946,0.2049500048160553,-0.11404299736022949},
    {2375,-0.049088999629020691,-1.074084997177124,-0.038940999656915665},
    {2376,-0.017436999827623367,-0.57973802089691162,0.18584500253200531},
    {2377,-0.014770000241696835,-0.66150301694869995,0.005311999935656786},
    {2378,-0.22905200719833374,-0.48305100202560425,0.12326399981975555},
    {2379,-0.12707099318504333,0.57452601194381714,-0.19420400261878967},
    {2380,0.010339000262320042,-0.054641999304294586,0.24501800537109375},
    {2381,0.0069010001607239246,0.12180600315332413,-0.38797399401664734},
    {2382,0.29025399684906006,0.10966199636459351,-30},
    {2383,-0.23804999887943268,-1.7352679967880249,-0.063809998333454132},
    {2384,0.062481001019477844,0.13523000478744507,-0.70301097631454468},
    {2385,0.0047109997831285,-0.46984100341796875,0.060341998934745789},
    {2386,-0.027815999463200569,0.69807600975036621,0.0013719999697059393},
    {2387,-0.017020000144839287,1.6870440244674683,-0.14314800500869751},
    {2388,-0.049754999577999115,0.79497700929641724,0.00077199999941512942},
    {2389,-0.07473299652338028,-1.0132360458374023,-0.019388999789953232},
    {2390,0.032009001821279526,0.14412100613117218,-0.42139101028442383},
    {2391,-0.094463996589183807,0.50682598352432251,-0.20478899776935577},
    {2392,-0.015426999889314175,-0.15811300277709961,0.17806899547576904},
    {2393,-0.0040540001355111599,-0.5436670184135437,0.031235000118613243},
    {2394,0.003008000086992979,-0.17376799881458282,0.30441701412200928},
    {2395,-0.010091999545693398,0.25103801488876343,-0.26224100589752197},
    {2396,-0.038818001747131348,0.93226701021194458,0.072659999132156372},
    {2397,0.034651998430490494,-0.033934999257326126,-0.85707902908325195},
    {2398,-0.0046729999594390392,0.34969300031661987,-0.048517998307943344},
    {2399,0.00068499997723847628,0.066573001444339752,-0.44973799586296082},
    {2400,0.03531700000166893,0.14275799691677094,-0.46726399660110474},
    {2401,-0.023569999262690544,-1.028607964515686,-0.045288000255823135},
    {2402,-0.0019109999993816018,-0.19652199745178223,0.28661000728607178},
    {2403,-0.016659000888466835,-0.77532202005386353,-0.008328000083565712},
    {2404,0.6606220006942749,0.13232499361038208,-3.5266680717468262},
    {2405,0.10970599949359894,-0.15547199547290802,1.4674140214920044},
    {2406,0.01350099965929985,0.15233400464057922,-1.3020930290222168},
    {2407,-0.022871999070048332,-0.7132599949836731,-0.0087040001526474953},
    {2408,-0.081821002066135406,1.1127580404281616,0.083219997584819794},
    {2409,-0.052728001028299332,0.93165099620819092,-0.17103999853134155},
    {2410,-0.025242000818252563,-0.19733799993991852,0.25359401106834412},
    {2411,-0.043818999081850052,0.41815200448036194,-0.24585500359535217},
    {2412,-0.018188999965786934,-0.51743197441101074,0.20174199342727661},
    {2413,0.023466000333428383,-0.043071001768112183,-1.0636579990386963},
    {2414,0.034216001629829407,0.053780999034643173,0.4970720112323761},
    {2415,0.025692999362945557,-0.23800100386142731,0.41651499271392822},
    {2416,-0.026565000414848328,-0.88574802875518799,0.1336590051651001},
    {2417,0.060942001640796661,-0.2066970020532608,0.58309000730514526},
    {2418,0.14474500715732574,0.13282300531864166,-3.1449348926544189},
    {2419,0.053410999476909637,-0.17325200140476227,0.69190698862075806},
    {2420,0.011408000253140926,0.054822001606225967,0.30240398645401001},
    {2421,-0.0023179999552667141,0.15820899605751038,-0.31973201036453247},
    {2422,-0.029695000499486923,0.71274799108505249,0.058136001229286194},
    {2423,0.027249999344348907,-0.15754100680351257,0.92143797874450684},
    {2424,-0.0036200000904500484,-0.34548398852348328,0.20220999419689178},
    {2425,-0.012578999623656273,-0.55650299787521362,0.020388999953866005},
    {2426,-0.088849000632762909,-3.6100010871887207,0.13164199888706207},
    {2427,-0.019256999716162682,0.51908999681472778,-0.1928430050611496},
    {2428,-0.016666999086737633,-0.087499998509883881,0.15812499821186066},
    {2429,0.012931999750435352,0.027405999600887299,-0.551239013671875},
    {2430,-0.013431999832391739,0.23457799851894379,-0.043235000222921371},
    {2431,0.018810000270605087,-0.039680998772382736,-0.94373297691345215},
    {2432,-0.0064349998719990253,0.45703700184822083,-0.0040520001202821732},
    {2433,-0.0242490004748106,-0.76248002052307129,-0.019857000559568405},
    {2434,-0.029667999595403671,-3.7412509918212891,0.11250600218772888},
    {2435,0.0051150000654160976,-0.63781797885894775,0.011223999783396721},
    {2436,-0.0057819997891783714,0.1937440037727356,-0.082042001187801361},
    {2437,0.016606999561190605,-0.16192099452018738,1.1334990262985229},
    {2438,0.038228001445531845,0.021105000749230385,0.7626420259475708},
    {2439,-0.057094000279903412,-1.6974929571151733,-0.059762001037597656},
    {2440,-0.053883001208305359,1.1850190162658691,0.090966999530792236},
    {2441,-0.0026110000908374786,-0.40941199660301208,0.083820998668670654},
    {2442,0.29714399576187134,0.15529899299144745,-1.0995409488677979},
    {2443,-0.089063003659248352,0.48947200179100037,-0.20041200518608093},
    {2444,-0.056193001568317413,-0.2458139955997467,0.14365500211715698},
    {2445,0.037004999816417694,-0.048168998211622238,-1.2310709953308105},
    {2446,-0.0084840003401041031,0.43372601270675659,0.013779999688267708},
    {2447,-0.0024379999376833439,0.18949699401855469,-0.32294198870658875},
    {2448,-0.071639999747276306,-0.43979001045227051,0.22730199992656708},
    {2449,0.0052260002121329308,-0.20548400282859802,0.50933301448822021},
    {2450,-0.0061360001564025879,0.31157198548316956,0.070680998265743256},
    {2451,0.015595000237226486,-0.30934798717498779,0.15627700090408325},
    {2452,0.025995999574661255,0.13821600377559662,-0.17616599798202515},
    {2453,-0.012085000053048134,-0.51070201396942139,0.058440998196601868},
    {2454,-0.067836001515388489,0.47757101058959961,-0.071446001529693604},
    {2455,-0.014715000055730343,0.45238900184631348,-0.19861400127410889},
    {2456,0.025118999183177948,0.12954899668693542,-0.86266398429870605},
    {2457,0.018826000392436981,-0.041570000350475311,-1.1354700326919556},
    {2458,-0.021263999864459038,-0.34738001227378845,0.15779499709606171},
    {2459,0.0094609996303915977,0.0048639997839927673,-0.61654800176620483},
    {2460,0.22957700490951538,0.081372998654842377,0.69841402769088745},
    {2461,-0.038061998784542084,1.1616369485855103,-0.14976699650287628},
    {2462,-0.013484999537467957,-0.32036399841308594,0.17365099489688873},
    {2463,0.036238998174667358,-0.18158499896526337,0.61956697702407837},
    {2464,0.0067210001870989799,0.00079600000753998756,0.4244140088558197},
    {2465,0.096525996923446655,-0.14696800708770752,1.2525680065155029},
    {2466,-0.035656999796628952,-0.3978169858455658,0.1419139951467514},
    {2467,0.010772000066936016,-0.18194000422954559,0.59762197732925415},
    {2468,0.079279996454715729,0.14642499387264252,-0.78836899995803833},
    {2469,0.032841000705957413,-0.062408000230789185,-1.4227490425109863},
    {2470,-0.027781000360846519,0.34033098816871643,0.030670000240206718},
    {2471,-0.0040339999832212925,0.31084701418876648,-0.22595700621604919},
    {2472,0.0074260002002120018,-0.038936998695135117,0.31702101230621338},
    {2473,0.1121399998664856,-0.17578299343585968,0.6505659818649292},
    {2474,-0.11878100037574768,-1.0092990398406982,0.11069700121879578},
    {2475,-0.041584998369216919,-0.53806400299072266,0.019905000925064087},
    {2476,-0.027966000139713287,0.4814319908618927,0.033590998500585556},
    {2477,-0.12506400048732758,0.26352199912071228,-0.25737899541854858},
    {2478,0.23666900396347046,0.036508001387119293,0.90655601024627686},
    {2479,-0.029475999996066093,-0.60048800706863403,0.0095880003646016121},
    {2480,0.037792999297380447,0.1550620049238205,-0.95733499526977539},
    {2481,0.072044000029563904,-0.14525899291038513,1.3676730394363403},
    {2482,0.0097759999334812164,0.012915999628603458,0.21640899777412415},
    {2483,0.052154000848531723,-0.016359999775886536,-0.88356298208236694},
    {2484,-0.043790999799966812,0.35829600691795349,0.065131001174449921},
    {2485,-0.038378998637199402,1.1961040496826172,-0.14971500635147095},
    {2486,-0.09883899986743927,-0.61834001541137695,0.12786200642585754},
    {2487,-0.12190700322389603,-1.827612042427063,-0.064862996339797974},
    {2488,-0.11981700360774994,-30,0.11323300004005432},
    {2489,0.030910000205039978,-0.23934000730514526,0.36332899332046509},
    {2490,0.010800999589264393,-0.035140000283718109,0.27707898616790771},
    {2491,0.056844998151063919,-0.15524299442768097,1.0802700519561768},
    {2492,0.001028000027872622,-0.061202999204397202,0.20508000254631042},
    {2493,-0.028273999691009521,-0.64778000116348267,0.023917000740766525},
    {2494,-0.16013599932193756,1.0892050266265869,0.058389000594615936},
    {2495,0.00496299983933568,-0.25806298851966858,0.20834599435329437},
    {2496,0.046937000006437302,0.13886299729347229,-1.5662620067596436},
    {2497,0.024286000058054924,-0.20728300511837006,0.52430999279022217},
    {2498,0.070202000439167023,0.14796899259090424,-1.3095090389251709},
    {2499,0.0098120002076029778,0.02790600061416626,-0.50864601135253906},
    {2500,-0.056200999766588211,1.2618130445480347,0.063801996409893036},
    {2501,0.10982800275087357,-0.12850099802017212,3.0776169300079346},
    {2502,0.020910000428557396,-0.68559402227401733,0.38984298706054688},
    {2503,0.0350320003926754,-0.47724398970603943,0.45027199387550354},
    {2504,0.039799001067876816,-0.47011101245880127,0.42702499032020569},
    {2505,-0.0048409998416900635,0.2561430037021637,-0.66556298732757568},
    {2506,0.0023439999204128981,-0.48083499073982239,0.28013798594474792},
    {2507,0.0253129992634058,-0.23948200047016144,0.44191798567771912},
    {2508,-0.032193001359701157,0.76086699962615967,-0.25059100985527039},
    {2509,0.075409002602100372,-0.3497459888458252,0.34380298852920532},
    {2510,-0.018469000235199928,-0.7908560037612915,0.034788001328706741},
    {2511,-0.012802000157535076,0.47107800841331482,-0.060006000101566315},
    {2512,-0.026598000898957253,0.6711609959602356,-0.24257500469684601},
    {2513,0.021988999098539352,0.24717499315738678,-0.48301699757575989},
    {2514,0.14654099941253662,-0.21504099667072296,0.72055900096893311},
    {2515,0.0035310001112520695,0.27930998802185059,-0.34339898824691772},
    {2516,0.0094010001048445702,0.055861998349428177,-0.82143598794937134},
    {2517,-0.0086390003561973572,-0.99620598554611206,0.1887499988079071},
    {2518,-0.039193000644445419,-1.1945559978485107,-0.029198000207543373},
    {2519,0.024855000898241997,0.14987599849700928,-0.54137802124023438},
    {2520,-0.034995000809431076,-1.4210180044174194,-0.042314000427722931},
    {2521,-0.018378999084234238,-0.28242599964141846,0.15581800043582916},
    {2522,-0.013592000119388103,0.47317099571228027,-0.21937200427055359},
    {2523,0.0062629999592900276,-0.059714000672101974,0.60625898838043213},
    {2524,-0.018478000536561012,-0.85647201538085938,-0.013783999718725681},
    {2525,0.014236000366508961,0.1665479987859726,-0.27713999152183533},
    {2526,-0.032547000795602798,-1.1728240251541138,-0.040185000747442245},
    {2527,-0.0026410000864416361,0.2651430070400238,-0.056343000382184982},
    {2528,-0.00087799999164417386,0.036556001752614975,-0.55075198411941528},
    {2529,0.047371998429298401,-0.042614001780748367,0.48194900155067444},
    {2530,-0.0070790001191198826,0.28698998689651489,-0.32923001050949097},
    {2531,-0.043145999312400818,-1.4065419435501099,0.12836399674415588},
    {2532,0.020592000335454941,-0.21435299515724182,0.53981798887252808},
    {2533,-0.022367000579833984,0.33718299865722656,0.045212000608444214},
    {2534,0.050039999186992645,-0.25121700763702393,0.41750499606132507},
    {2535,0.061794999986886978,0.040084999054670334,0.68779802322387695},
    {2536,-0.041861999779939651,0.53027397394180298,-0.22901999950408936},
    {2537,-0.003195999888703227,0.25161498785018921,-0.21514600515365601},
    {2538,0.024255000054836273,0.0072320001199841499,-0.72519099712371826},
    {2539,-0.01730399951338768,-0.49958199262619019,0.18394500017166138},
    {2540,-0.0041470001451671124,0.085211999714374542,-0.46364700794219971},
    {2541,-0.01436999998986721,-0.52258902788162231,0.2389259934425354},
    {2542,-0.0090399999171495438,-0.63250398635864258,0.032551001757383347},
    {2543,-0.12373100221157074,1.2856210470199585,0.076545000076293945},
    {2544,-0.082221999764442444,0.83208197355270386,-0.18590599298477173},
    {2545,0.065659001469612122,0.11298800259828568,-30},
    {2546,-0.031582999974489212,-1.3485900163650513,-0.047097001224756241},
    {2547,-0.079636000096797943,-1.3533639907836914,0.15668800473213196},
    {2548,-0.018880000337958336,0.40300300717353821,-0.25148901343345642},
    {2549,-0.0050149997696280479,-0.26287099719047546,0.18582500517368317},
    {2550,-0.012218000367283821,0.58692401647567749,-0.19427700340747833},
    {2551,0.0012710000155493617,-0.16688999533653259,0.23006899654865265},
    {2552,0.029743999242782593,0.012520000338554382,-0.66723597049713135},
    {2553,0.028175000101327896,-0.017060000449419022,0.64579397439956665},
    {2554,0.030345000326633453,-0.24178700149059296,0.34878900647163391},
    {2555,-0.017325999215245247,-0.53599399328231812,0.20995999872684479},
    {2556,-0.084178000688552856,0.75093299150466919,-0.17593200504779816},
    {2557,0.0074950000271201134,-0.16188099980354309,0.30657500028610229},
    {2558,0.056494999676942825,-0.17318800091743469,1.001615047454834},
    {2559,-0.0052939997985959053,0.23417599499225616,-0.065347000956535339},
    {2560,-0.014945000410079956,0.25018900632858276,-0.30591198801994324},
    {2561,0.054919000715017319,0.13121999800205231,-0.93765097856521606},
    {2562,-0.019721999764442444,-0.83978497982025146,-0.023473000153899193},
    {2563,-0.067158997058868408,2.3586840629577637,0.082970999181270599},
    {2564,-0.014325999654829502,0.1881449967622757,-0.31221601366996765},
    {2565,0.029841000214219093,0.1482509970664978,-0.8468170166015625},
    {2566,0.051883000880479813,-0.043731000274419785,-1.3366169929504395},
    {2567,0.041127000004053116,0.17660099267959595,-0.60904097557067871},
    {2568,-0.12865099310874939,-0.98701000213623047,-0.03778500109910965},
    {2569,0.0024170000106096268,-0.16119599342346191,0.32675701379776001},
    {2570,0.0077030002139508724,-0.23841500282287598,0.2931939959526062},
    {2571,0.045520000159740448,0.14424599707126617,-1.5010160207748413},
    {2572,-0.078700996935367584,-1.0394560098648071,-0.045375999063253403},
    {2573,0.0078619997948408127,0.19633600115776062,-0.14472399652004242},
    {2574,-0.013458999805152416,-0.90634697675704956,-0.03804900124669075},
    {2575,0.0288270004093647,-0.029473999515175819,0.60058397054672241},
    {2576,-0.027365999296307564,-0.99804002046585083,-0.038653001189231873},
    {2577,-0.07291799783706665,0.73361498117446899,0.057440001517534256},
    {2578,-0.013988999649882317,0.27892601490020752,-0.26516300439834595},
    {2579,0.043242998421192169,0.0047760000452399254,0.35925900936126709},
    {2580,0.029533000662922859,-0.20083999633789062,0.51202899217605591},
    {2581,-0.031897000968456268,0.64721697568893433,-0.0013760000001639128},
    {2582,0.037868998944759369,-0.18363800644874573,0.61343097686767578},
    {2583,-0.022417999804019928,-0.29187899827957153,0.18194800615310669},
    {2584,0.058958999812602997,-0.066451996564865112,-1.9290030002593994},
    {2585,0.031222999095916748,-0.012732000090181828,0.61560797691345215},
    {2586,0.037484999746084213,-0.2085690051317215,0.44363999366760254},
    {2587,-0.020966000854969025,-0.35712799429893494,0.24252200126647949},
    {2588,-0.025477999821305275,1.0846560001373291,-0.15054400265216827},
    {2589,-0.0072570000775158405,0.21302600204944611,-0.18308199942111969},
    {2590,-0.050983000546693802,0.51736801862716675,-0.1883309930562973},
    {2591,-0.020640000700950623,-0.44030201435089111,0.22745999693870544},
    {2592,0.010672999545931816,0.03505999967455864,-0.51665002107620239},
    {2593,0.031895998865365982,0.013228000141680241,0.34915199875831604},
    {2594,-0.023824999108910561,0.34118801355361938,-0.21510200202465057},
    {2595,-0.006068000104278326,0.32937398552894592,-0.28523799777030945},
    {2596,0.023881999775767326,-0.25333800911903381,0.2629610002040863},
    {2597,0.027966000139713287,0.14049099385738373,-0.49887099862098694},
    {2598,0.01460300013422966,-0.015395999886095524,-0.76958000659942627},
    {2599,0.10872399806976318,0.19069600105285645,-0.3239310085773468},
    {2600,-0.014038000255823135,0.34924700856208801,-0.22358700633049011},
    {2601,0.0040440000593662262,-0.038329001516103745,0.51177299022674561},
    {2602,-0.0049769999459385872,-0.42888298630714417,0.049173999577760696},
    {2603,-0.085183002054691315,0.66624599695205688,0.007807999849319458},
    {2604,0.0021559998858720064,-0.49135199189186096,0.069555997848510742},
    {2605,0.36384499073028564,0.12997099757194519,-1.8949509859085083},
    {2606,0.22082500159740448,-0.057211998850107193,-1.4281120300292969},
    {2607,-0.016140000894665718,-0.57589399814605713,0.18062500655651093},
    {2608,-0.048330001533031464,0.97308498620986938,-0.16513000428676605},
    {2609,0.01752999983727932,0.17932699620723724,-0.27948901057243347},
    {2610,-0.034309998154640198,-0.81072497367858887,-0.016596000641584396},
    {2611,-0.0045830002054572105,0.27908998727798462,-0.0074519999325275421},
    {2612,0.12896400690078735,-0.13508500158786774,2.5411539077758789},
    {2613,0.030361000448465347,-0.068419001996517181,0.28734099864959717},
    {2614,0.044086001813411713,-0.18135899305343628,0.65413200855255127},
    {2615,0.0030159999150782824,-0.15690499544143677,0.26963800191879272},
    {2616,-0.026336999610066414,0.29175600409507751,-0.2527410089969635},
    {2617,-0.027866000309586525,0.4438750147819519,0.055038001388311386},
    {2618,0.011725000105798244,-0.19346499443054199,0.46656700968742371},
    {2619,0.0015689999563619494,-0.0082360003143548965,0.25700899958610535},
    {2620,-0.0035550000611692667,-0.42430898547172546,0.071174003183841705},
    {2621,-0.031695000827312469,-0.85393500328063965,0.16916200518608093},
    {2622,-0.032097000628709793,0.83784902095794678,-0.17597299814224243},
    {2623,0.1554419994354248,0.099550001323223114,2.3873300552368164},
    {2624,0.08804599940776825,-0.18725299835205078,0.62384301424026489},
    {2625,-0.0016720000421628356,0.25008699297904968,-0.065118998289108276},
    {2626,0.009340999647974968,-0.35378900170326233,0.10715000331401825},
    {2627,0.037138000130653381,0.16387000679969788,-0.91718399524688721},
    {2628,0.080183997750282288,-0.14812999963760376,1.4895190000534058},
    {2629,-0.00079100002767518163,-0.21326899528503418,0.19676400721073151},
    {2630,-0.0050400001928210258,-0.71318697929382324,0.0018240000354126096},
    {2631,0.11962399631738663,0.033098999410867691,1.0441709756851196},
    {2632,-0.0045280000194907188,-0.27308499813079834,0.27229800820350647},
    {2633,-0.029639000073075294,0.36225798726081848,0.056795001029968262},
    {2634,0.026650000363588333,-0.048041000962257385,-0.9672350287437439},
    {2635,0.044422000646591187,0.1305290013551712,-0.35077300667762756},
    {2636,-0.024359999224543571,-1.0766899585723877,-0.051222998648881912},
    {2637,0.019734999164938927,0.026238000020384789,0.28070500493049622},
    {2638,0.0054930001497268677,-0.26111298799514771,0.2101140022277832},
    {2639,-0.23200300335884094,-1.7748440504074097,0.11482600122690201},
    {2640,-0.025614000856876373,0.29900801181793213,-0.2250249981880188},
    {2641,-0.0064949998632073402,0.19563800096511841,-0.099762998521327972},
    {2642,0.0039840000681579113,-0.43021500110626221,0.081261001527309418},
    {2643,-0.035813000053167343,-0.50987398624420166,0.16345900297164917},
    {2644,-0.014169000089168549,0.77978098392486572,-0.17476299405097961},
    {2645,-0.1264210045337677,-0.63047897815704346,0.1272830069065094},
    {2646,0.068677999079227448,-0.046447999775409698,-1.1128979921340942},
    {2647,0.085864998400211334,0.11835400015115738,-4.8235158920288086},
    {2648,0.01551199983805418,-0.017467999830842018,-0.63693398237228394},
    {2649,0.081091001629829407,0.086133003234863281,2.4559431076049805},
    {2650,0.018495000898838043,0.040229000151157379,-0.50858199596405029},
    {2651,-0.086320996284484863,-1.9006760120391846,0.11019100248813629},
    {2652,0.072355002164840698,-0.062111999839544296,-1.416517972946167},
    {2653,-0.078179001808166504,0.88849300146102905,0.04236999899148941},
    {2654,0.096681997179985046,-0.22094200551509857,0.3357509970664978},
    {2655,-0.039875999093055725,0.5780479907989502,0.045347999781370163},
    {2656,-0.0095349997282028198,-0.54175698757171631,0.0032399999909102917},
    {2657,0.00040600000647827983,-0.081549003720283508,0.35837900638580322},
    {2658,0.012107999995350838,-0.20280399918556213,0.43768000602722168},
    {2659,-0.02087399922311306,0.41469898819923401,-0.04556800052523613},
    {2660,0.057888001203536987,-0.029009999707341194,-0.91822302341461182},
    {2661,0.00013200000103097409,-0.11772400140762329,0.20000000298023224},
    {2662,-0.01713700033724308,0.33004799485206604,-0.23055200278759003},
    {2663,0.030655000358819962,-0.021545000374317169,0.26878198981285095},
    {2664,-0.00078699999721720815,-0.44100698828697205,0.049157999455928802},
    {2665,0.088036999106407166,0.11782000213861465,-2.8293309211730957},
    {2666,-0.039028998464345932,0.91777199506759644,-0.15827399492263794},
    {2667,0.080105997622013092,0.11289200186729431,-1.9937280416488647},
    {2668,0.039538998156785965,-0.14357399940490723,1.3085240125656128},
    {2669,0.020684000104665756,0.20048099756240845,-0.044186998158693314},
    {2670,-0.067037999629974365,0.32618600130081177,-0.20550400018692017},
    {2671,0.046815000474452972,0.15825299918651581,-0.95535099506378174},
    {2672,0.078443996608257294,-0.074651002883911133,-2.11614990234375},
    {2673,0.066380001604557037,0.11641900241374969,-1.6113519668579102},
    {2674,0.030053999274969101,-0.16562600433826447,0.70025402307510376},
    {2675,0.017119999974966049,0.22627699375152588,-0.40114998817443848},
    {2676,0.020073000341653824,-0.19389699399471283,0.44420298933982849},
    {2677,0.033101998269557953,0.11637499928474426,-1.5771679878234863},
    {2678,-0.014882000163197517,-0.89680302143096924,-0.042010001838207245},
    {2679,-0.010281000286340714,0.35602998733520508,-0.013124000281095505},
    {2680,-0.02869500033557415,-0.46039599180221558,0.026801999658346176},
    {2681,-0.0047189998440444469,0.23788799345493317,-0.065518997609615326},
    {2682,0.32201600074768066,-0.02848999947309494,-0.84234601259231567},
    {2683,-0.017045000568032265,-0.5093880295753479,0.16057600080966949},
    {2684,-0.0073469998314976692,-0.54154998064041138,0.0047320001758635044},
    {2685,-0.03000199981033802,-0.88785797357559204,0.13621799647808075},
    {2686,-0.011292999610304832,0.80615198612213135,-0.16159500181674957},
    {2687,0.0047749998047947884,0.012968000024557114,0.55079901218414307},
    {2688,0.0050710001960396767,-0.045728001743555069,-1.0766259431838989},
    {2689,0.1934410035610199,0.071262001991271973,1.1694519519805908},
    {2690,0.0053750001825392246,-0.19736200571060181,0.38206899166107178},
    {2691,-0.068276003003120422,-5.4372339248657227,0.11151900142431259},
    {2692,-0.034933000802993774,0.44793400168418884,-0.18657900393009186},
    {2693,0.0051219998858869076,-0.014871999621391296,0.18413899838924408},
    {2694,0.095311999320983887,-0.1511709988117218,0.94991499185562134},
    {2695,-0.062849000096321106,0.46473601460456848,0.038405001163482666},
    {2696,-0.1704069972038269,-1.6499999761581421,-0.063236996531486511},
    {2697,0.010583999566733837,-0.038348998874425888,0.41913801431655884},
    {2698,-0.041579000651836395,0.34461900591850281,-0.2118770033121109},
    {2699,0.12718600034713745,0.12398199737071991,-2.1254889965057373},
    {2700,0.08255700021982193,-0.062024001032114029,-1.4875819683074951},
    {2701,0.085293002426624298,0.017087999731302261,0.32076600193977356},
    {2702,0.055544000118970871,-0.27414000034332275,0.18976399302482605},
    {2703,0.0045650000683963299,-0.17920200526714325,0.2796730101108551},
    {2704,0.012997999787330627,-0.32297500967979431,0.26941800117492676},
    {2705,0.057891998440027237,0.12644399702548981,-0.60713499784469604},
    {2706,-0.0228240005671978,-0.49682098627090454,0.022376999258995056},
    {2707,0.048312000930309296,0.043607000261545181,0.48537799715995789},
    {2708,0.025714000687003136,-0.042950998991727829,-0.93023502826690674},
    {2709,0.006926999893039465,-0.0029680000152438879,0.34296301007270813},
    {2710,-0.034446999430656433,-1.5299769639968872,-0.061014998704195023},
    {2711,0.029387999325990677,0.037595998495817184,0.64172399044036865},
    {2712,-0.0024319998919963837,0.099088996648788452,-0.39688101410865784},
    {2713,-0.095944002270698547,0.62419098615646362,-0.45875200629234314},
    {2714,0.016834000125527382,-0.93072801828384399,0.2156360000371933},
    {2715,0.02604999952018261,-0.40532299876213074,0.4225659966468811},
    {2716,0.00036500001442618668,0.095288001000881195,-0.63298100233078003},
    {2717,-0.0066940002143383026,0.37243801355361938,-0.30332401394844055},
    {2718,0.018874000757932663,-0.23357200622558594,0.4033069908618927},
    {2719,-0.00016300000424962491,0.042886998504400253,-0.77796798944473267},
    {2720,-0.076259002089500427,-0.49628499150276184,0.16335399448871613},
    {2721,0.050149001181125641,0.032747000455856323,-0.80047899484634399},
    {2722,-0.0029239999130368233,-0.50002801418304443,0.25480601191520691},
    {2723,0.016243999823927879,0.038913000375032425,-0.7072489857673645},
    {2724,0.037811998277902603,-0.066267997026443481,0.73868799209594727},
    {2725,-0.012319999746978283,0.48696398735046387,-0.24485599994659424},
    {2726,0.058003999292850494,0.1345909982919693,-0.13232100009918213},
    {2727,0.0048630000092089176,-0.44172900915145874,0.14005599915981293},
    {2728,0.045690998435020447,0.031217999756336212,0.89818298816680908},
    {2729,0.021321000531315804,0.012008000165224075,-0.86066198348999023},
    {2730,0.15679100155830383,0.014055999927222729,0.85332900285720825},
    {2731,-0.010328999720513821,0.29022800922393799,-0.29478800296783447},
    {2732,0.0024290001019835472,-0.40439900755882263,0.19400200247764587},
    {2733,-0.023338999599218369,0.32945200800895691,-0.25712698698043823},
    {2734,-0.0068970001302659512,-0.53352999687194824,0.21635200083255768},
    {2735,-0.034403000026941299,-1.4425489902496338,-0.044682998210191727},
    {2736,-0.021235000342130661,-0.79017502069473267,0.19084100425243378},
    {2737,0.0020620001014322042,-0.26931199431419373,0.31488001346588135},
    {2738,-0.0042190002277493477,-0.54464399814605713,0.16574600338935852},
    {2739,-0.014334999956190586,0.022105000913143158,-0.62342500686645508},
    {2740,-0.0082120001316070557,-0.49884998798370361,0.19237099587917328},
    {2741,-0.009335000067949295,-0.79131197929382324,-0.014143999665975571},
    {2742,-0.03793799877166748,0.7984129786491394,-0.033799000084400177},
    {2743,0.0047059999778866768,-0.33163401484489441,0.20726299285888672},
    {2744,-0.0044499998912215233,-0.27256301045417786,0.18402199447154999},
    {2745,0.0052189999260008335,-0.53096002340316772,0.052607998251914978},
    {2746,-0.0095399999991059303,-0.56485402584075928,0.19269399344921112},
    {2747,0.044969998300075531,-0.17411500215530396,0.95382601022720337},
    {2748,0.014209000393748283,-0.091949000954627991,0.2483610063791275},
    {2749,0.16380199790000916,-0.058497000485658646,-1.6404409408569336},
    {2750,0.0025579999200999737,0.23447999358177185,-0.092734001576900482},
    {2751,-0.0038499999791383743,0.17880700528621674,-0.35844099521636963},
    {2752,-0.025221999734640121,-0.42903000116348267,0.20244500041007996},
    {2753,-0.019415000453591347,0.58016300201416016,-0.18806399405002594},
    {2754,0.014419999904930592,0.032846998423337936,0.81980502605438232},
    {2755,0.051582999527454376,0.069176003336906433,-0.45866298675537109},
    {2756,-0.037960000336170197,-1.2553000450134277,0.14332899451255798},
    {2757,-0.029560999944806099,0.53151798248291016,-0.20596499741077423},
    {2758,-0.039110999554395676,1.1658719778060913,0.053897000849246979},
    {2759,-0.029159000143408775,0.39307600259780884,-0.22184500098228455},
    {2760,-0.08361700177192688,-0.73744499683380127,0.14268200099468231},
    {2761,0.42004001140594482,-0.14277400076389313,1.7894840240478516},
    {2762,0.060005001723766327,0.11976700276136398,-1.8886189460754395},
    {2763,-0.018981000408530235,-1.4148449897766113,-0.056522998958826065},
    {2764,-0.0060049998573958874,0.44170799851417542,-0.10200800001621246},
    {2765,-0.058214001357555389,-1.3918470144271851,-0.04826899990439415},
    {2766,-0.012271000072360039,0.51317697763442993,-0.093696996569633484},
    {2767,0.046585999429225922,-0.05748400092124939,-1.4283169507980347},
    {2768,0.0012110000243410468,-0.080891996622085571,0.32333201169967651},
    {2769,-0.088642001152038574,-0.86449098587036133,-0.033146999776363373},
    {2770,-0.023184999823570251,0.52162200212478638,-0.016168000176548958},
    {2771,0.043090000748634338,-0.16153800487518311,1.0915000438690186},
    {2772,0.00020599999697878957,-0.17091499269008636,0.31236699223518372},
    {2773,0.0089159999042749405,-0.006703999824821949,-0.68810397386550903},
    {2774,-0.017752999439835548,0.63292801380157471,-0.0042360001243650913},
    {2775,0.0062299999408423901,-0.33637198805809021,0.12790599465370178},
    {2776,0.022770000621676445,-0.034703999757766724,0.39141800999641418},
    {2777,-0.021534999832510948,0.64765101671218872,-0.20097799599170685},
    {2778,0.061758998781442642,0.054297000169754028,0.90700101852416992},
    {2779,-0.078069999814033508,0.65523397922515869,-0.19754399359226227},
    {2780,0.011315000243484974,0.19385300576686859,-0.51707297563552856},
    {2781,-0.025590000674128532,-0.93096500635147095,-0.031546998769044876},
    {2782,-0.038058999925851822,-0.68326902389526367,0.12709100544452667},
    {2783,0.0097970003262162209,0.015523999929428101,-0.63347899913787842},
    {2784,-0.013841999694705009,1.0060529708862305,0.06281299889087677},
    {2785,0.0083459997549653053,-0.23383200168609619,0.30982699990272522},
    {2786,-0.071439996361732483,-0.72505402565002441,0.17148299515247345},
    {2787,0.01000600028783083,-0.22071999311447144,0.35266199707984924},
    {2788,0.11005300283432007,0.16662000119686127,-0.74318999052047729},
    {2789,0.035310998558998108,-0.23982700705528259,0.41435998678207397},
    {2790,-0.11174699664115906,0.51045399904251099,0.0022319999989122152},
    {2791,-0.11367800086736679,0.90475201606750488,-0.16615299880504608},
    {2792,0.01666799932718277,0.14024500548839569,-0.52178502082824707},
    {2793,-0.0080340001732110977,-0.66178399324417114,0.0037640000227838755},
    {2794,-0.033096998929977417,0.80185902118682861,0.059385001659393311},
    {2795,0.012547999620437622,-0.33545500040054321,0.14578600227832794},
    {2796,-0.042073998600244522,-0.55509102344512939,0.13266600668430328},
    {2797,0.025221999734640121,-0.061631999909877777,-1.3678770065307617},
    {2798,-0.024268999695777893,0.34185099601745605,-0.0074160001240670681},
    {2799,-0.012280000373721123,0.27745801210403442,-0.31033900380134583},
    {2800,-0.11377099901437759,1.1719540357589722,0.083681002259254456},
    {2801,-0.084771998226642609,0.81694799661636353,-0.1783750057220459},
    {2802,-0.024552000686526299,-0.186272993683815,0.14340099692344666},
    {2803,-0.0090269995853304863,0.32659199833869934,-0.23541299998760223},
    {2804,0.011177999898791313,0.19761200249195099,-0.02170100063085556},
    {2805,-0.029366999864578247,-0.93414801359176636,-0.021704999729990959},
    {2806,0.006364000029861927,0.025573000311851501,0.46412798762321472},
    {2807,0.014026000164449215,-0.21228599548339844,0.40078800916671753},
    {2808,-0.013341999612748623,0.74202698469161987,0.029001999646425247},
    {2809,0.28422799706459045,-0.19243599474430084,0.4363119900226593},
    {2810,-0.23724000155925751,0.69736397266387939,0.069307997822761536},
    {2811,-0.1116970032453537,0.39147201180458069,-0.20922000706195831},
    {2812,0.12787500023841858,-0.072555996477603912,0.36088201403617859},
    {2813,-0.062900997698307037,0.95424997806549072,-0.15402799844741821},
    {2814,0.017439000308513641,-0.051134999841451645,0.27750301361083984},
    {2815,0.0012319999514147639,0.075627997517585754,-0.36456099152565002},
    {2816,0.027495000511407852,0.051844000816345215,0.41562598943710327},
    {2817,-0.043543998152017593,0.71969997882843018,-0.17132200300693512},
    {2818,0.011025999672710896,0.14354600012302399,-0.65403002500534058},
    {2819,0.020865999162197113,0.040089000016450882,-0.45743298530578613},
    {2820,-0.022304000332951546,0.53855001926422119,0.07166299968957901},
    {2821,0.032492000609636307,-0.045991998165845871,-1.0047069787979126},
    {2822,0.012269999831914902,0.034334998577833176,0.42431798577308655},
    {2823,0.0083820000290870667,-0.25850600004196167,0.2626349925994873},
    {2824,0.0373539999127388,0.15692499279975891,-1.0429090261459351},
    {2825,-0.01411100011318922,-0.73177701234817505,-0.020276999101042747},
    {2826,0.05706699937582016,0.083360001444816589,1.5661499500274658},
    {2827,0.0049680001102387905,-0.35318198800086975,0.14698399603366852},
    {2828,-0.024492999538779259,0.28325900435447693,-0.003464000066742301},
    {2829,-0.011254999786615372,-0.84017497301101685,-0.03625199943780899},
    {2830,0.034533001482486725,0.14998500049114227,-0.87367099523544312},
    {2831,0.024303000420331955,-0.18787500262260437,0.59483999013900757},
    {2832,-0.0078790001571178436,0.44315698742866516,-0.056570999324321747},
    {2833,0.035142000764608383,-0.056494999676942825,-1.361719012260437},
    {2834,0.0046259998343884945,-0.31161698698997498,0.25447699427604675},
    {2835,-0.083131000399589539,1.6424349546432495,-0.14429399371147156},
    {2836,-0.014015999622642994,-0.77819502353668213,0.17173300683498383},
    {2837,0.0012450000504031777,-0.23191399872303009,0.28527900576591492},
    {2838,-0.016803000122308731,-0.35965099930763245,0.20412999391555786},
    {2839,-0.076747998595237732,0.78050500154495239,-0.15612800419330597},
    {2840,-0.23671999573707581,1.1813700199127197,0.078111998736858368},
    {2841,-0.10057400166988373,-0.4710409939289093,0.079172998666763306},
    {2842,0.001323999953456223,0.22262699902057648,-0.37099799513816833},
    {2843,0.02215299941599369,-0.038649000227451324,-0.92274999618530273},
    {2844,-0.11246199905872345,0.41899600625038147,0.080411002039909363},
    {2845,0.016481000930070877,-0.16756699979305267,0.71842402219772339},
    {2846,0.068113997578620911,0.15719899535179138,-0.87681102752685547},
    {2847,0.016011999920010567,-0.0041600000113248825,-0.59327799081802368},
    {2848,0.0046640001237392426,-0.030153999105095863,0.48345300555229187},
    {2849,0.0067579997703433037,-0.22667400538921356,0.33662301301956177},
    {2850,0.0047289999201893806,-0.060373999178409576,0.3145810067653656},
    {2851,0.0025869999080896378,-0.29872599244117737,0.17787499725818634},
    {2852,0.0028989999555051327,0.21890200674533844,-0.29567098617553711},
    {2853,-0.030053999274969101,1.2150429487228394,-0.14354999363422394},
    {2854,0.014181000180542469,0.012451999820768833,0.55490100383758545},
    {2855,-0.060527000576257706,-1.493399977684021,-0.065227001905441284},
    {2856,-0.019882999360561371,-0.38526400923728943,0.19761200249195099},
    {2857,0.031218999996781349,-0.21281200647354126,0.29446500539779663},
    {2858,0.018271999433636665,0.00097200000891461968,0.66814202070236206},
    {2859,0.001108999946154654,-0.62467902898788452,-0.0016599999507889152},
    {2860,-0.036713998764753342,-0.42333900928497314,0.12084700167179108},
    {2861,0.012044000439345837,0.025882000103592873,-0.5073239803314209},
    {2862,0.074749000370502472,0.13184699416160583,-0.21739600598812103},
    {2863,-0.2347320020198822,1.1775610446929932,-0.15114699304103851},
    {2864,0.14096499979496002,0.033991001546382904,0.39923098683357239},
    {2865,0.0061789997853338718,-0.31806701421737671,0.11681699752807617},
    {2866,-0.057216998189687729,0.8439909815788269,0.083889000117778778},
    {2867,-0.055227000266313553,0.36888301372528076,-0.18913400173187256},
    {2868,-0.02158300019800663,-0.52161800861358643,0.15772600471973419},
    {2869,0.025747999548912048,-0.059921998530626297,-1.067499041557312},
    {2870,-0.013098999857902527,0.78958398103713989,0.052099999040365219},
    {2871,0.0022799998987466097,-1.170443058013916,-0.059356998652219772},
    {2872,0.0088060004636645317,0.041717998683452606,0.66352599859237671},
    {2873,-0.0089699998497962952,-0.35862699151039124,0.060458000749349594},
    {2874,0.0040230001322925091,0.20979399979114532,-0.24806000292301178},
    {2875,0.025017000734806061,-0.18795900046825409,0.3954710066318512},
    {2876,-0.0059009999968111515,0.25663900375366211,-0.094919003546237946},
    {2877,0.0043850000947713852,0.033139001578092575,-0.46075400710105896},
    {2878,-0.033771999180316925,-0.9888160228729248,0.14636899530887604},
    {2879,0.044523000717163086,-0.1328669935464859,1.579679012298584},
    {2880,-0.040929000824689865,0.33877098560333252,0.074970997869968414},
    {2881,0.039351999759674072,-0.18327899277210236,0.46980699896812439},
    {2882,-0.070322997868061066,-0.98322701454162598,0.11808100342750549},
    {2883,0.035743001848459244,-0.033050999045372009,-0.8361089825630188},
    {2884,-0.042961999773979187,1.1670809984207153,0.080692000687122345},
    {2885,-0.021007999777793884,0.63869798183441162,-0.17626300454139709},
    {2886,-0.15742200613021851,-0.23302499949932098,0.12517499923706055},
    {2887,0.0078659998252987862,-0.22037999331951141,0.27196800708770752},
    {2888,0.023622000589966774,0.16127300262451172,-0.43329000473022461},
    {2889,0.074692003428936005,-0.16991999745368958,0.58884900808334351},
    {2890,-0.00064799998654052615,0.25842899084091187,-0.035911999642848969},
    {2891,-0.016290999948978424,-0.76764398813247681,-0.020472999662160873},
    {2892,-0.033133998513221741,-0.27180099487304688,0.14325700700283051},
    {2893,0.048797998577356339,0.076408997178077698,-0.41445198655128479},
    {2894,0.0022869999520480633,-0.038628999143838882,0.20753799378871918},
    {2895,0.045304000377655029,-0.17777900397777557,0.63461399078369141},
    {2896,0.10705800354480743,0.18972299993038177,-0.51236200332641602},
    {2897,-0.040525000542402267,0.70614999532699585,-0.17803299427032471},
    {2898,0.031968999654054642,0.068149998784065247,0.68733102083206177},
    {2899,-0.057617001235485077,0.75170499086380005,-0.15764999389648438},
    {2900,0.013593999668955803,0.19411900639533997,-0.24561899900436401},
    {2901,0.071396000683307648,-0.046881001442670822,-0.88198298215866089},
    {2902,-0.014895999804139137,-0.44532400369644165,0.17679899930953979},
    {2903,-0.010026000440120697,0.65122699737548828,-0.16709999740123749},
    {2904,0.0037589999847114086,-0.058301001787185669,0.34483298659324646},
    {2905,0.016263000667095184,-0.1558150053024292,0.86432701349258423},
    {2906,-0.040176000446081161,-0.61028599739074707,0.1179639995098114},
    {2907,0.027080999687314034,-0.049601998180150986,-0.89990001916885376},
    {2908,0.052420001477003098,0.11297199875116348,-1.0833640098571777},
    {2909,-0.01916000060737133,-0.7988010048866272,-0.034079000353813171},
    {2910,-0.0037730000913143158,-0.19124099612236023,0.21535199880599976},
    {2911,0.075762003660202026,-0.13421699404716492,1.6807060241699219},
    {2912,-0.022173000499606133,0.48600998520851135,0.003616000059992075},
};
static const haar_stage_t haar_stages[] = {
    {0,9,-5.0425500869750977},
    {9,16,-4.9842400550842285},
    {25,27,-4.6551899909973145},
    {52,32,-4.4531588554382324},
    {84,52,-4.3864588737487793},
    {136,53,-4.1299300193786621},
    {189,62,-4.0218091011047363},
    {251,72,-3.8832089900970459},
    {323,83,-3.8424909114837646},
    {406,91,-3.6478610038757324},
    {497,99,-3.870048999786377},
    {596,115,-3.7160909175872803},
    {711,127,-3.5645289421081543},
    {838,135,-3.702599048614502},
    {973,136,-3.4265899658203125},
    {1109,137,-3.5125269889831543},
    {1246,159,-3.5939640998840332},
    {1405,155,-3.3933560848236084},
    {1560,169,-3.2396929264068604},
    {1729,196,-3.2103500366210938},
    {1925,197,-3.2772979736328125},
    {2122,181,-3.31964111328125},
    {2303,199,-3.2573320865631104},
    {2502,211,-3.3703000545501709},
    {2713,200,-2.9928278923034668},
};


static unsigned int haar_sum(const unsigned int *ii, int w,
                             int x0, int y0, int x1, int y1)
{
    return ii[y1 * (w + 1) + x1] - ii[y0 * (w + 1) + x1]
         - ii[y1 * (w + 1) + x0] + ii[y0 * (w + 1) + x0];
}

static uint64_t haar_sum64(const uint64_t *ii, int w,
                           int x0, int y0, int x1, int y1)
{
    return ii[y1 * (w + 1) + x1] - ii[y0 * (w + 1) + x1]
         - ii[y1 * (w + 1) + x0] + ii[y0 * (w + 1) + x0];
}

static int haar_window(const unsigned int *ii, const uint64_t *qq, int w,
                       int x, int y, float scale, int win, float *score)
{
    const int nstage = (int)(sizeof(haar_stages) / sizeof(haar_stages[0]));
    float inv = 1.0f / (float)(win * win);
    unsigned int sum = haar_sum(ii, w, x, y, x + win, y + win);
    uint64_t sq = haar_sum64(qq, w, x, y, x + win, y + win);
    float mean = (float)sum * inv;
    float var = (float)sq * inv - mean * mean;
    float sd = var > 1.0f ? sqrtf(var) : 1.0f;
    int si;
    for (si = 0; si < nstage; si++) {
        haar_stage_t st = haar_stages[si];
        float acc = 0.0f;
        int ni;
        for (ni = 0; ni < st.n; ni++) {
            haar_node_t node = haar_nodes[st.first + ni];
            haar_feature_t feature = haar_features[node.feature];
            float value = 0.0f;
            int ri;
            for (ri = 0; ri < feature.n; ri++) {
                haar_rect_t r = haar_rects[feature.first + ri];
                int rx = x + (int)lrintf((float)r.x * scale);
                int ry = y + (int)lrintf((float)r.y * scale);
                int rw = (int)lrintf((float)r.w * scale);
                int rh = (int)lrintf((float)r.h * scale);
                value += r.weight * (float)haar_sum(ii, w, rx, ry, rx + rw, ry + rh);
            }
            value *= inv;
            acc += value < node.threshold * sd ? node.left : node.right;
        }
        if (acc < st.threshold) return 0;
        *score = acc - st.threshold;
    }
    return 1;
}

static int haar_detect(const unsigned char *gray, int w, int h, haar_box_t *best)
{
    unsigned int *ii = xcalloc((size_t)(w + 1) * (size_t)(h + 1), sizeof(*ii));
    uint64_t *qq = xcalloc((size_t)(w + 1) * (size_t)(h + 1), sizeof(*qq));
    int x, y, found = 0;
    float scale;
    best->score = -1.0f;
    for (x = 0; x <= w; x++) { ii[x] = 0; qq[x] = 0; }
    for (y = 1; y <= h; y++) {
        unsigned int row = 0;
        uint64_t qrow = 0;
        ii[y * (w + 1)] = 0; qq[y * (w + 1)] = 0;
        for (x = 1; x <= w; x++) {
            int v = gray[(y - 1) * w + x - 1];
            row += (unsigned int)v; qrow += (uint64_t)(v * v);
            ii[y * (w + 1) + x] = ii[(y - 1) * (w + 1) + x] + row;
            qq[y * (w + 1) + x] = qq[(y - 1) * (w + 1) + x] + qrow;
        }
    }
    for (scale = 1.5f; scale * 24.0f <= (float)w && scale * 24.0f <= (float)h;
         scale *= 1.05f) {
        int win = (int)lrintf(scale * 24.0f);
        int step = win / 12;
        if (step < 2) step = 2;
        for (y = 0; y + win < h; y += step) {
            for (x = 0; x + win < w; x += step) {
                float score = 0.0f;
                if (haar_window(ii, qq, w, x, y, scale, win, &score)) {
                    float rank = score / (float)(win * win);
                    found++;
                    if (getenv("KF_BOXES")) msg("haar candidate %d,%d,%d score %.3f", x, y, win, score);
                    if (rank > best->score) {
                        best->x = x; best->y = y; best->size = win;
                        best->score = rank;
                    }
                }
            }
        }
    }
    free(ii); free(qq);
    return found;
}

static int kf_find_face(const unsigned char *rgb, const unsigned char *gray,
                        int w, int h,
                        float *outx, float *outy, float *outw, float *outh)
{
    unsigned char *small;
    haar_box_t best;
    int sw = w > 192 ? 192 : w;
    int sh = h > 144 ? 144 : h;
    int x, y;
    (void)rgb;
    *outx = *outy = *outw = *outh = 0.0f;
    if (sw < 48 || sh < 48) return 0;
    small = xmalloc((size_t)sw * (size_t)sh);
    for (y = 0; y < sh; y++) for (x = 0; x < sw; x++)
        small[y * sw + x] = gray[(int)((float)y * h / sh) * w + (int)((float)x * w / sw)];
    if (!haar_detect(small, sw, sh, &best)) {
        free(small);
        if (getenv("KF_PROBE")) msg("kf: no Haar face");
        return 0;
    }
    free(small);
    *outx = (float)best.x / sw;
    *outy = (float)best.y / sh;
    *outw = (float)best.size / sw;
    *outh = (float)best.size / sh;
    if (getenv("KF_PROBE"))
        msg("kf: Haar box=%d,%d,%d score=%.3f", best.x, best.y, best.size, best.score);
    return 1;
}

/* A face has to be seen on several consecutive frames before it is believed.
 * This is what stops one noisy frame - or a bright patch that happens to look
 * like a face for an instant - from driving the avatar. */
static int track_confirm(track_t *t, int have_face)
{
    if (have_face) { if (t->confirm < 8) t->confirm++; }
    else t->confirm = 0;
    return t->confirm >= 3;
}

/* Self check for the face gate: a synthetic frame of an empty room (no skin
 * anywhere) must produce no face, and a synthetic frame with a skin-coloured
 * face must produce one.  Run with --verify. */
static int verify_face_gate(void)
{
    const int W = 320, H = 240;
    unsigned char *rgb = xmalloc((size_t)W * H * 3);
    unsigned char *gray = xmalloc((size_t)W * H);
    float bx, by, bw, bh;
    int x, y, fail = 0;

    for (y = 0; y < H; y++) for (x = 0; x < W; x++) {
        int i = (y * W + x) * 3, r, g, b;
        if (y < 150)      { r = 226; g = 220; b = 210; }  /* cream wall */
        else if (y < 200) { r = 150; g = 140; b = 130; }  /* floor      */
        else              { r = 90;  g = 85;  b = 80;  }  /* bed        */
        rgb[i] = (unsigned char)r; rgb[i + 1] = (unsigned char)g; rgb[i + 2] = (unsigned char)b;
    }
    gray_from_rgb(rgb, W * H, gray);
    if (kf_find_face(rgb, gray, W, H, &bx, &by, &bw, &bh)) {
        msg("verify: FAIL - empty room reported as a face (%.2f %.2f %.2f %.2f)", bx, by, bw, bh);
        fail = 1;
    } else {
        msg("verify: empty room correctly rejected");
    }

    /* A realistic frontal head: dark hair above, dark shoulders below, skin
     * in between.  The features sit where a face box puts them (eyes about a
     * third of the way down, mouth about two thirds), which is how they sit
     * on a real face too. */
    for (y = 0; y < H; y++) for (x = 0; x < W; x++) {
        int i = (y * W + x) * 3, r, g, b;
        float dx = (x - 160.0f) / 44.0f, dy = (y - 112.0f) / 58.0f;
        if (dx * dx + dy * dy < 1.0f) { r = 214; g = 176; b = 148; }
        else                          { r = 38;  g = 42;  b = 48; }
        if (y >= 170) { r = 34; g = 38; b = 44; }
        if (abs(x - 140) < 7 && abs(y - 88) < 4) { r = 30; g = 28; b = 26; }
        if (abs(x - 179) < 7 && abs(y - 88) < 4) { r = 30; g = 28; b = 26; }
        if (abs(x - 160) < 12 && abs(y - 123) < 5) { r = 30; g = 28; b = 26; }
        rgb[i] = (unsigned char)r; rgb[i + 1] = (unsigned char)g; rgb[i + 2] = (unsigned char)b;
    }
    gray_from_rgb(rgb, W * H, gray);
    if (!kf_find_face(rgb, gray, W, H, &bx, &by, &bw, &bh)) {
        msg("verify: FAIL - face frame produced no face");
        fail = 1;
    } else {
        msg("verify: face frame detected (%.2f %.2f %.2f %.2f)", bx, by, bw, bh);
    }

    free(rgb); free(gray);
    msg(fail ? "verify: FAILED" : "verify: PASS");
    return fail;
}



/* Feature layout inside the face box, measured on real footage: the eyes sit
 * about 30% of the width either side of centre and about 30% down; the mouth
 * about 78% down.  These positions are tracked and smoothed, never taken from
 * a raw blob, which is what used to make the eyes and mouth fly off the face. */
#define KF_EYE_DX   0.19f
#define KF_EYE_DY   0.20f
#define KF_MOUTH_DY 0.58f


/* ---- helpers for the landmark tracker ---- */
static float kf_mean(const unsigned char *g, int w, int h, int x0, int y0, int x1, int y1)
{
    int x, y, n = 0; double s = 0;
    if (x0 < 0) x0 = 0;
    if (y0 < 0) y0 = 0;
    if (x1 > w) x1 = w;
    if (y1 > h) y1 = h;
    if (x1 <= x0 || y1 <= y0) return 128.0f;
    for (y = y0; y < y1; y++) for (x = x0; x < x1; x++) { s += g[y * w + x]; n++; }
    return (float)(s / n);
}

/* bounded darkest-window search: the feature can move at most (rx,ry) pixels from its prediction, so it can never jump across the face. */
static void kf_refine(const unsigned char *g, int w, int h, int px, int py, int rx, int ry, int hw, int hh, int *ox, int *oy)
{
    int dx, dy, bx = px, by = py;
    float best = 1e30f;
    for (dy = -ry; dy <= ry; dy += 2) {
        for (dx = -rx; dx <= rx; dx += 2) {
            float m = kf_mean(g, w, h, px + dx - hw, py + dy - hh, px + dx + hw, py + dy + hh);
            if (m < best) { best = m; bx = px + dx; by = py + dy; }
        }
    }
    *ox = bx;
    *oy = by;
}

/* Width and height of the connected dark run around a feature.  This is the
 * image-space equivalent of the eye/mouth aspect ratios used by Kalidoface;
 * dividing by the inter-eye distance makes it independent of camera range. */
static void kf_dark_span(const unsigned char *g, int w, int h, int cx, int cy,
                         int rx, int ry, float threshold, int *ow, int *oh)
{
    int x0 = cx, x1 = cx, y0 = cy, y1 = cy, x, y, miss;
    if (cx < 0 || cx >= w || cy < 0 || cy >= h) { *ow = *oh = 0; return; }
    for (x = cx - 1, miss = 0; x >= cx - rx && x >= 0 && miss < 2; x--)
        if (g[cy * w + x] < threshold) { x0 = x; miss = 0; } else miss++;
    for (x = cx + 1, miss = 0; x <= cx + rx && x < w && miss < 2; x++)
        if (g[cy * w + x] < threshold) { x1 = x; miss = 0; } else miss++;
    for (y = cy - 1, miss = 0; y >= cy - ry && y >= 0 && miss < 2; y--)
        if (g[y * w + cx] < threshold) { y0 = y; miss = 0; } else miss++;
    for (y = cy + 1, miss = 0; y <= cy + ry && y < h && miss < 2; y++)
        if (g[y * w + cx] < threshold) { y1 = y; miss = 0; } else miss++;
    *ow = x1 - x0 + 1; *oh = y1 - y0 + 1;
}

static float kf_remap(float v, float lo, float hi)
{
    return clampf((v - lo) / (hi - lo), 0.0f, 1.0f);
}

static void kf_dark_extent(const unsigned char *g, int w, int h, int cx, int cy,
                           int rx, int ry, float threshold, int *ow, int *oh)
{
    int x, y, x0 = cx, x1 = cx, y0 = cy, y1 = cy;
    for (x = cx - rx > 0 ? cx - rx : 0; x <= cx + rx && x < w; x++) {
        float m = kf_mean(g, w, h, x, cy - 1, x + 1, cy + 2);
        if (m < threshold) { if (x < x0) x0 = x; if (x > x1) x1 = x; }
    }
    for (y = cy - ry > 0 ? cy - ry : 0; y <= cy + ry && y < h; y++) {
        float m = kf_mean(g, w, h, cx - 1, y, cx + 2, y + 1);
        if (m < threshold) { if (y < y0) y0 = y; if (y > y1) y1 = y; }
    }
    *ow = x1 - x0 + 1; *oh = y1 - y0 + 1;
}


static void track_update(track_t *t, const unsigned char *gray, int w, int h, int have_face)
{
    int fx, fy, fw, fh, i, p[2][2], m[2], hw, hh, rx, ry;
    float facemean;
    if (have_face == 0) {
        t->lost++;
        t->eyes_found = 0;
        t->mouth_found = 0;
        for (i = 0; i < 2; i++) t->eye_open[i] += (1.0f - t->eye_open[i]) * 0.1f;
        t->mouth_h *= 0.9f;
        return;
    }
    fx = (int)(t->cx * w - t->w * w * 0.5f);
    fy = (int)(t->cy * h - t->h * h * 0.5f);
    fw = (int)(t->w * w);
    fh = (int)(t->h * h);
    if (fw < 24 || fh < 24) return;
    if (t->prior == 0) {
        t->prior = 1;
        t->eye_open[0] = 1.0f;
        t->eye_open[1] = 1.0f;
    }

    facemean = kf_mean(gray, w, h, fx, fy, fx + fw, fy + fh);
    t->thr = facemean;
    hw = fw / 12; if (hw < 3) hw = 3;
    hh = fh / 28; if (hh < 2) hh = 2;
    rx = fw / 20; if (rx < 3) rx = 3;
    ry = fh / 20; if (ry < 3) ry = 3;
    p[0][0] = fx + (int)(fw * (0.5f - KF_EYE_DX));
    p[0][1] = fy + (int)(fh * KF_EYE_DY);
    p[1][0] = fx + (int)(fw * (0.5f + KF_EYE_DX));
    p[1][1] = p[0][1];
    for (i = 0; i < 2; i++) {
        int ex, ey, sw, sh;
        float em, threshold, target = t->eye_open[i];
        kf_refine(gray, w, h, p[i][0], p[i][1], rx, ry, hw, hh, &ex, &ey);
        em = kf_mean(gray, w, h, ex - hw, ey - hh, ex + hw, ey + hh);
        threshold = em + (facemean - em) * 0.35f;
        kf_dark_span(gray, w, h, ex, ey, hw, hh * 2, threshold, &sw, &sh);
        if (sw > 1 && facemean - em > 0.5f) {
            /* Kalidoface Rb(): eye aspect ratio / 0.285, then remap. */
            float ear = (float)sh / ((float)sw * 0.285f);
            target = kf_remap(ear, 0.30f, 0.50f);
        }
        t->eye_open[i] = track_smooth(t->eye_open[i], target, 18.0f, 0.033f);
        t->eye_score[i] = clampf(1.0f - t->eye_open[i], 0.0f, 1.0f);
        t->eye[i][0] = (float)ex / w;
        t->eye[i][1] = (float)ey / h;
        if (getenv("KF_PROBE")) msg("eye%d=(%d,%d) span=%d,%d open=%.3f", i, ex, ey, sw, sh, target);
    }
    t->eyes_found = 1;

    m[0] = fx + fw / 2;
    m[1] = fy + (int)(fh * KF_MOUTH_DY);
    {
        int mx, my, sw, sh;
        int mh = fw / 9; if (mh < 4) mh = 4;
        int mv = fh / 26; if (mv < 3) mv = 3;
        float mm, threshold, ex0, ex1, ey_avg, eye_dist;
        kf_refine(gray, w, h, m[0], m[1], rx, ry, mh, mv, &mx, &my);
        mm = kf_mean(gray, w, h, mx - mh, my - mv, mx + mh, my + mv);
        threshold = mm + (facemean - mm) * 0.65f;
        kf_dark_extent(gray, w, h, mx, my, (int)(fw * 0.22f), (int)(fh * 0.10f),
                       threshold, &sw, &sh);
        ex0 = t->eye[0][0] * w; ex1 = t->eye[1][0] * w;
        ey_avg = (t->eye[0][1] + t->eye[1][1]) * 0.5f * h;
        eye_dist = fabsf(ex1 - ex0);
        if (eye_dist < 1.0f) eye_dist = 1.0f;
        t->mouth_h = (float)sh / eye_dist;
        t->mouth_w = (float)sw / eye_dist;
        t->mouth_open = t->mouth_h;
        t->mouth_wide = t->mouth_w;
        t->mouth[0] = (float)mx / w;
        t->mouth[1] = (float)my / h;
        t->mouth_found = 1;

        /* Estimate relative head geometry rather than treating the fixed eye
         * position inside the detection box as pitch.  A short calibration
         * learns the user's neutral eye/mouth ratios, like Kalidoface's
         * normalized head frame, without inventing a depth translation. */
        {
            float offx = ((float)mx - (ex0 + ex1) * 0.5f) / eye_dist;
            float offy = ((float)my - ey_avg) / eye_dist;
            if (t->neutral_frames == 0) {
                t->neutral_mouth_x = offx; t->neutral_mouth_y = offy;
            } else if (t->neutral_frames < 45) {
                t->neutral_mouth_x = lerpf(t->neutral_mouth_x, offx, 0.03f);
                t->neutral_mouth_y = lerpf(t->neutral_mouth_y, offy, 0.03f);
            }
            if (t->neutral_frames < 45) t->neutral_frames++;
            t->yaw = clampf((offx - t->neutral_mouth_x) * 1.4f, -0.55f, 0.55f);
            t->pitch = clampf((offy - t->neutral_mouth_y) * 0.35f, -0.15f, 0.15f);
            t->roll = clampf(atan2f(t->eye[1][1] - t->eye[0][1],
                                    t->eye[1][0] - t->eye[0][0]), -0.5f, 0.5f);
            t->brow_raise = 0.0f;
        }
        if (getenv("KF_PROBE"))
            msg("mouth=(%d,%d) span=%d,%d open=%.3f wide=%.3f neutral=%.3f,%.3f",
                mx, my, sw, sh, t->mouth_open, t->mouth_wide,
                t->neutral_mouth_x, t->neutral_mouth_y);
    }
    t->lost = 0;
}

/* smooth a value towards its target with an exponential filter */
static float track_smooth(float cur, float target, float rate, float dt) {
    float k = 1.0f - expf(-rate * dt);
    return cur + (target - cur) * k;
} 

/* convert the tracker state into a VRM pose (expressions + head rotation) */
static void track_to_pose(track_t *t, pose_t *pose, float dt, float *mouth_hist, int mh_len) {
    float open, wide, joy;
    float o_l, o_r;
    int i;
    open = t->mouth_found ? t->mouth_open : 0.0f;
    wide = t->mouth_found ? t->mouth_wide : 0.0f;
    o_l = t->eyes_found ? clampf(t->eye_open[0], 0.0f, 1.0f) : 1.0f;
    o_r = t->eyes_found ? clampf(t->eye_open[1], 0.0f, 1.0f) : 1.0f;
    for (i = mh_len - 1; i > 0; i--) mouth_hist[i] = mouth_hist[i - 1];
    mouth_hist[0] = open;

    /* Kalidoface Ps(): smile from mouth.x, suppressed by unequal eyes and
     * reduced as the common blink value increases. */
    joy = kf_remap(wide - 0.4f, 0.0f, 0.5f);
    if (fabsf(o_l - o_r) > 1e-4f) joy = 0.0f;
    else joy *= 1.0f - kf_remap(o_l, 0.2f, 0.8f);
    if (fabsf(o_l - o_r) > 0.02f) {
        pose->expr[EX_BLINK] = 0.0f;
        pose->expr[EX_BLINK_L] = track_smooth(pose->expr[EX_BLINK_L], clampf(1.0f - o_l, 0.0f, 1.0f), 25.0f, dt);
        pose->expr[EX_BLINK_R] = track_smooth(pose->expr[EX_BLINK_R], clampf(1.0f - o_r, 0.0f, 1.0f), 25.0f, dt);
    } else {
        pose->expr[EX_BLINK_L] = track_smooth(pose->expr[EX_BLINK_L], 0.0f, 25.0f, dt);
        pose->expr[EX_BLINK_R] = track_smooth(pose->expr[EX_BLINK_R], 0.0f, 25.0f, dt);
        pose->expr[EX_BLINK] = track_smooth(pose->expr[EX_BLINK], clampf(1.0f - o_l - joy, 0.0f, 1.0f), 25.0f, dt);
    }
    {
        /* Direct C port of Kalidokit eF(): normalized mouth height/width to
         * A/E/I/O/U.  Keeping the ratios separate avoids the old hard-coded
         * dark-pixel thresholds that produced either 0% or a fully open mouth. */
        float mx = (kf_remap(wide, 0.45f, 0.9f) - 0.3f) * 2.0f;
        float y = kf_remap(open, 0.17f, 0.5f);
        float m = clampf(kf_remap(mx, 0.0f, 1.0f) * 2.0f * kf_remap(y, 0.2f, 0.7f), 0.0f, 1.0f);
        float a = y * 0.4f + y * (1.0f - m) * 0.6f;
        float ou = y * kf_remap(1.0f - m, 0.0f, 0.3f) * 0.1f;
        float e = kf_remap(ou, 0.2f, 1.0f) * (1.0f - m) * 0.3f;
        float oh = (1.0f - m) * kf_remap(y, 0.3f, 1.0f) * 0.4f;
        pose->expr[EX_AA] = track_smooth(pose->expr[EX_AA], a * 0.8f - joy, 18.0f, dt);
        pose->expr[EX_EE] = track_smooth(pose->expr[EX_EE], e * 0.8f - joy, 18.0f, dt);
        pose->expr[EX_IH] = track_smooth(pose->expr[EX_IH], m - joy, 18.0f, dt);
        pose->expr[EX_OU] = track_smooth(pose->expr[EX_OU], ou * 0.8f - joy, 18.0f, dt);
        pose->expr[EX_OH] = track_smooth(pose->expr[EX_OH], oh * 0.8f - joy, 18.0f, dt);
    }
    pose->expr[EX_HAPPY] = track_smooth(pose->expr[EX_HAPPY], joy, 8.0f, dt);
    {   int k;
        for (k = 0; k < EX_COUNT; k++) {
            if (pose->expr[k] < 0.0f) pose->expr[k] = 0.0f;
            if (pose->expr[k] > 1.0f) pose->expr[k] = 1.0f;
        }
    }
    {   /* Kalidoface neck limits are yaw/pitch +-0.8 and roll +-0.3.  Pitch
         * remains more conservative here because large-head VRMs exaggerate
         * its apparent forward/back displacement. */
        float yaw = clampf(t->yaw, -0.55f, 0.55f);
        float pitch = clampf(t->pitch * 0.25f, -0.04f, 0.04f);
        float roll = clampf(t->roll, -0.30f, 0.30f);
        quat qy, qx, qz, qhead;
        float a, w;
        if (t->lost > 40) { yaw = 0.0f; pitch = 0.0f; roll = 0.0f; }
        qy = quat_axis_angle(v3(0, 1, 0), -yaw);
        qx = quat_axis_angle(v3(1, 0, 0), pitch);
        qz = quat_axis_angle(v3(0, 0, 1), roll);
        qhead = quat_mul(quat_mul(qy, qx), qz);
        a = 0.6f + clampf(fabsf(yaw + pitch + roll) * 40.0f, 0.0f, 1.0f) * 0.4f;
        w = clampf((0.04f + dt * 4.0f) * a, 0.0f, 1.0f);
        pose->head_rot = quat_slerp(pose->head_rot, qhead, w);
        pose->neck_rot = quat_slerp(pose->neck_rot, quat_id(), w);
    }
    /* pupils follow the head only while both eyes are open */
    if (o_l > 0.5f && o_r > 0.5f) {
        float ey = clampf(-t->yaw * 0.35f, -0.4f, 0.4f);
        float ex = clampf(t->pitch * 0.25f, -0.3f, 0.3f);
        quat q = quat_mul(quat_axis_angle(v3(0, 1, 0), ey), quat_axis_angle(v3(1, 0, 0), ex));
        pose->eye_rot[0] = quat_slerp(pose->eye_rot[0], q, 1.0f - expf(-10.0f * dt));
        pose->eye_rot[1] = pose->eye_rot[0];
    } else {
        pose->eye_rot[0] = quat_slerp(pose->eye_rot[0], quat_id(), 1.0f - expf(-10.0f * dt));
        pose->eye_rot[1] = pose->eye_rot[0];
    }
}

/* ==========================================================================
 * 11. on-screen text (embedded 8x8 bitmap font, no font library)
 * ========================================================================== */
typedef struct {
    unsigned int tex;
    int x, y, w, h;
} hud_text_t;

/* Render one UTF-8 line into an RGBA texture.  Basic Latin uses the embedded
 * public-domain font; a non-ASCII codepoint is represented by '?'. */
static int text_line(const char *utf8, int r, int g, int b, hud_text_t *out) {
    unsigned char chars[256];
    int ng = 0, i, row, col;
    const unsigned char *p = (const unsigned char *)utf8;
    const int scale = 2;
    int W, H;
    unsigned char *buf;
    out->w = out->h = 0;
    while (*p && ng < (int)sizeof(chars)) {
        unsigned int c = *p++;
        if (c < 0x80) {
            chars[ng++] = (unsigned char)c;
        } else {
            int extra = (c & 0xE0) == 0xC0 ? 1 : (c & 0xF0) == 0xE0 ? 2 :
                        (c & 0xF8) == 0xF0 ? 3 : 0;
            while (extra-- > 0 && (*p & 0xC0) == 0x80) p++;
            chars[ng++] = '?';
        }
    }
    if (ng == 0) return -1;
    W = ng * 8 * scale + 4;
    H = 8 * scale + 4;
    buf = xcalloc((size_t)W * (size_t)H * 4, 1);
    for (i = 0; i < ng; i++) {
        for (row = 0; row < 8; row++) {
            unsigned char bits = font8x8_basic[chars[i]][row];
            for (col = 0; col < 8; col++) {
                int dx, dy;
                if ((bits & (1u << col)) == 0) continue;
                for (dy = 0; dy < scale; dy++) for (dx = 0; dx < scale; dx++) {
                    int x = 2 + i * 8 * scale + col * scale + dx;
                    int y = 2 + row * scale + dy;
                    unsigned char *d = buf + ((size_t)y * (size_t)W + (size_t)x) * 4;
                    d[0] = (unsigned char)r; d[1] = (unsigned char)g;
                    d[2] = (unsigned char)b; d[3] = 255;
                }
            }
        }
    }
    if (out->tex == 0) glGenTextures(1, &out->tex);
    glBindTexture(GL_TEXTURE_2D, out->tex);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, W, H, 0, GL_RGBA, GL_UNSIGNED_BYTE, buf);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);
    free(buf);
    out->w = W; out->h = H;
    return 0;
}

/* draw an axis aligned textured quad in pixel coordinates */
static void draw_quad_px(int x, int y, int w, int h, unsigned int tex, float sx, float sy, float a, int screen_w, int screen_h, int flipv, int mode) {
    float v[16];
    float v0 = flipv ? sy : 0.0f, v1 = flipv ? 0.0f : sy;
    mat4 op = mat4_ortho(0, (float)screen_w, (float)screen_h, 0, -1, 1);
    if (tex == 0) return;
    v[0] = (float)x; v[1] = (float)y; v[2] = 0; v[3] = v0;
    v[4] = (float)(x + w); v[5] = (float)y; v[6] = sx; v[7] = v0;
    v[8] = (float)(x + w); v[9] = (float)(y + h); v[10] = sx; v[11] = v1;
    v[12] = (float)x; v[13] = (float)(y + h); v[14] = 0; v[15] = v1;
    glUseProgram(R.tex_prog);
    glUniform1i(R.tex_u_mode, mode);
    glUniformMatrix4fv(R.tex_u_proj, 1, GL_FALSE, op.m);
    glUniform4f(R.tex_u_color, 1, 1, 1, a);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, tex);
    glUniform1i(R.tex_u_tex, 0);
    glBindVertexArray(R.tex_vao);
    glBindBuffer(GL_ARRAY_BUFFER, R.tex_vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(v), v, GL_STREAM_DRAW);
    glDrawArrays(GL_TRIANGLE_FAN, 0, 4);
    glBindVertexArray(0);
}

/* ==========================================================================
 * 12. application: window, event loop, camera driven pose, rendering
 * ========================================================================== */
typedef struct {
    gltf_t *g;
    cam_t cam;
    track_t track;
    pose_t pose;
    float mouth_hist[8];
    int tracking;
    int face_only;
    int show_cam;
    int show_hud;
    int show_overlay;
    int win_w, win_h;
    float yaw, pitch, dist;
    int drag;
    int last_mx, last_my;
    double t_start, t_last;
    int frames;
    double fps;
    hud_text_t txt[8];
    int ntxt;
    unsigned int cam_prev_tex;
    texture_t *textures;
    int ntex;
    int face_ok;
} app_t;

static const char *USAGE =
    "vrmv4l - minimal VRM avatar viewer driven by a V4L2 webcam\n"
    "\n"
    "Usage: vrmv4l --model <file.vrm> [options]\n"
    "\n"
    "Options:\n"
    "  --model <path>     VRM file to display (VRM 1.0 or VRM 0.x), required\n"
    "  --camera <dev>     V4L2 capture device (default /dev/video0)\n"
    "  --width <n>        requested camera width (default 640)\n"
    "  --height <n>       requested camera height (default 480)\n"
    "  --no-camera        run without a webcam (idle animation only)\n"
    "  --vulkan           use Vulkan 1.1 (Intel ANV) when available\n"
    "  --no-track         open the camera but do not drive the avatar\n"
    "  --faceonly         frame head-to-chest, track face only, arms lowered\n"
    "  --test-track       drive the tracker from a synthetic face (testing)\n"
    "  --verify           run the face-gate self test and exit\n"
    "  --help             show this help and exit\n"
    "\n"
    "Interaction:\n"
    "  left mouse drag    orbit the avatar around its head\n"
    "  mouse wheel        zoom in / out\n"
    "  H                  toggle the on-screen information\n"
    "  T                  toggle the tracking debug overlay\n"
    "  C                  toggle the camera preview\n"
    "  R                  reset the view\n"
    "  Q / ESC            quit\n"
    "\n"
    "Build:\n"
    "  gcc -O2 -o vrmv4l vrmv4l.c -lGL -lX11 -lm\n"
    "\n"
    "Example:\n"
    "  ./vrmv4l --model model/bha2r.vrm\n";

/* orbit center: the head bone if present, else a point on the torso */
static float app_faceonly_distance(app_t *a)
{
    int chest = a->g->vrm.bone_node[HB_UPPERCHEST];
    float top, bottom, span;
    if (!a->g->bounds_ready || chest < 0 || chest >= a->g->node_count) return 0.62f;
    top = a->g->bmax.y;
    bottom = a->g->world[chest].m[13] - 0.04f;
    span = top - bottom;
    if (span < 0.20f) span = 0.20f;
    return clampf(span / (2.0f * tanf(0.75f * 0.5f)) * 1.10f, 0.30f, 1.50f);
}

static vec3 app_center(app_t *a) {
    int hb = a->g->vrm.bone_node[HB_HEAD];
    if (a->face_only && a->g->bounds_ready) {
        int chest = a->g->vrm.bone_node[HB_UPPERCHEST];
        if (hb >= 0 && hb < a->g->node_count && chest >= 0 && chest < a->g->node_count) {
            float bottom = a->g->world[chest].m[13] - 0.04f;
            return v3(a->g->world[hb].m[12],
                      (a->g->bmax.y + bottom) * 0.5f,
                      (a->g->world[hb].m[14] + a->g->world[chest].m[14]) * 0.5f);
        }
    }
    if (hb >= 0 && hb < a->g->node_count && a->g->world) {
        mat4 wm = a->g->world[hb];
        return v3(wm.m[12], wm.m[13] + 0.03f, wm.m[14]);
    }
    if (a->g->bounds_ready) return v3((a->g->bmin.x + a->g->bmax.x) * 0.5f,
                                     (a->g->bmin.y + a->g->bmax.y) * 0.62f,
                                     (a->g->bmin.z + a->g->bmax.z) * 0.5f);
    return v3(0, 1.45f, 0);
}

static void app_view_matrix(app_t *a, mat4 *out_vp, vec3 *out_center) {
    vec3 c = app_center(a);
    float asp = (float)a->win_w / (float)(a->win_h > 0 ? a->win_h : 1);
    float cy = cosf(a->pitch);
    vec3 eye;
    mat4 proj, view;
    eye = v3(c.x + sinf(a->yaw) * a->dist * cy, c.y + sinf(a->pitch) * a->dist, c.z + cosf(a->yaw) * a->dist * cy);
    proj = mat4_perspective(0.75f, asp, 0.01f, 100.0f);
    view = mat4_look_at(eye, c, v3(0, 1, 0));
    *out_vp = mat4_mul(proj, view);
    *out_center = c;
}

/* draw a list of coloured 2D line segments in pixel coordinates */
static void draw_lines_2d(const float *verts, int nverts) {
    mat4 ortho = mat4_ortho(0, 1, 1, 0, -1, 1);
    if (nverts <= 0) return;
    glUseProgram(R.line_prog);
    glUniformMatrix4fv(R.line_u_mvp, 1, GL_FALSE, ortho.m);
    glBindVertexArray(R.line_vao);
    glBindBuffer(GL_ARRAY_BUFFER, R.line_vbo);
    glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(sizeof(float) * 7 * (size_t)nverts), verts, GL_STREAM_DRAW);
    glDrawArrays(GL_LINES, 0, nverts);
    glBindVertexArray(0);
}

static void draw_rect(float x, float y, float w, float h, float r, float g, float b, float a, float *v, int *nv) {
    float x0 = x, y0 = y, x1 = x + w, y1 = y + h;
    float seg[4][4];
    int i;
    seg[0][0] = x0; seg[0][1] = y0; seg[0][2] = x1; seg[0][3] = y0;
    seg[1][0] = x1; seg[1][1] = y0; seg[1][2] = x1; seg[1][3] = y1;
    seg[2][0] = x1; seg[2][1] = y1; seg[2][2] = x0; seg[2][3] = y1;
    seg[3][0] = x0; seg[3][1] = y1; seg[3][2] = x0; seg[3][3] = y0;
    for (i = 0; i < 4; i++) {
        v[(*nv) * 7 + 0] = seg[i][0]; v[(*nv) * 7 + 1] = seg[i][1]; v[(*nv) * 7 + 2] = 0;
        v[(*nv) * 7 + 3] = r; v[(*nv) * 7 + 4] = g; v[(*nv) * 7 + 5] = b; v[(*nv) * 7 + 6] = a;
        (*nv)++;
        v[(*nv) * 7 + 0] = seg[i][2]; v[(*nv) * 7 + 1] = seg[i][3]; v[(*nv) * 7 + 2] = 0;
        v[(*nv) * 7 + 3] = r; v[(*nv) * 7 + 4] = g; v[(*nv) * 7 + 5] = b; v[(*nv) * 7 + 6] = a;
        (*nv)++;
    }
}

/* draw the tracking debug overlay */
static void app_draw_overlay(app_t *a) {
    float *v = xmalloc(sizeof(float) * 7 * 128);
    int nv = 0;
    track_t *t = &a->track;
    if (a->show_cam && a->cam.tex) {
        int pw = a->win_w / 4, ph = pw * a->cam.height / (a->cam.width ? a->cam.width : 1);
        draw_quad_px(10, a->win_h - ph - 10, pw, ph, a->cam.tex, 1.0f, 1.0f, 0.95f, a->win_w, a->win_h, 0, 0);
    }
    if (!a->show_overlay || !a->tracking) { free(v); return; }
    {
        float x = (t->cx - t->w * 0.5f) * a->win_w, y = (t->cy - t->h * 0.5f) * a->win_h;
        float w = t->w * a->win_w, h = t->h * a->win_h;
        draw_rect(x, y, w, h, 0.2f, 1.0f, 0.3f, 1.0f, v, &nv);
    }
    if (t->eyes_found) {
        int i;
        for (i = 0; i < 2; i++) {
            float ex = t->eye[i][0] * a->win_w, ey = t->eye[i][1] * a->win_h;
            float s = 8;
            draw_rect(ex - s, ey - s, s * 2, s * 2, 1.0f, 0.85f, 0.2f, 1.0f, v, &nv);
        }
    }
    if (t->mouth_found) {
        float mx = t->mouth[0] * a->win_w, my = t->mouth[1] * a->win_h;
        draw_rect(mx - 10, my - 6, 20, 12, 1.0f, 0.3f, 0.3f, 1.0f, v, &nv);
    }
    draw_lines_2d(v, nv);
    free(v);
}

static void app_draw_text(app_t *a, int x, int y) {
    int i;
    for (i = 0; i < a->ntxt; i++) {
        draw_quad_px(x, y + i * 18, a->txt[i].w, a->txt[i].h, a->txt[i].tex, 1.0f, 1.0f, 0.92f, a->win_w, a->win_h, 0, 1);
    }
}

static void app_hud(app_t *a, const char *status) {
    char line[256];
    int i;
    static double last_build = 0;
    static int cached = 0;
    if (!a->show_hud) { a->ntxt = 0; return; }
    if (cached && now_sec() - last_build < 0.25) { app_draw_text(a, 14, 12); return; }
    last_build = now_sec();
    cached = 1;
    a->ntxt = 0;
    text_line(a->g->vrm.title ? a->g->vrm.title : "vrm", 255, 255, 255, &a->txt[a->ntxt]);
    if (a->txt[a->ntxt].w) a->ntxt++;
    sprintf(line, "vrm%d  fps %.0f  dist %.2f", a->g->vrm.version, a->fps, a->dist);
    text_line(line, 190, 220, 255, &a->txt[a->ntxt]);
    if (a->txt[a->ntxt].w) a->ntxt++;
    text_line(status, 170, 255, 170, &a->txt[a->ntxt]);
    if (a->txt[a->ntxt].w) a->ntxt++;
    {
        const char *names[5] = { "AA", "IH", "OU", "EE", "OH" };
        for (i = 0; i < 5; i++) {
            float w = a->pose.expr[EX_AA + i];
            sprintf(line, "%s %3.0f%%", names[i], w * 100.0f);
            text_line(line, 255, (int)(220 - 120 * w), 200, &a->txt[a->ntxt]);
            if (a->txt[a->ntxt].w) a->ntxt++;
            if (a->ntxt >= 7) break;
        }
    }
    app_draw_text(a, 14, 12);
}

/* create an X11 window with an OpenGL 3.3 core context */
static int glx_init(app_t *a, Display **out_dpy, Window *out_win, GLXContext *out_ctx, int w, int h) {
    Display *dpy;
    int fb_attr[] = {
        GLX_X_RENDERABLE, True, GLX_DRAWABLE_TYPE, GLX_WINDOW_BIT,
        GLX_RENDER_TYPE, GLX_RGBA_BIT, GLX_RED_SIZE, 8, GLX_GREEN_SIZE, 8,
        GLX_BLUE_SIZE, 8, GLX_ALPHA_SIZE, 8, GLX_DEPTH_SIZE, 24,
        GLX_DOUBLEBUFFER, True, None
    };
    int n = 0, i;
    GLXFBConfig *fbcs;
    XVisualInfo *vi = 0;
    GLXFBConfig cfg = 0;
    int ctx_attr[] = { 0x2091, 3, 0x2092, 3, 0x9126, 0x1, None };
    PFNGLXCREATECONTEXTATTRIBSARBPROC create_attribs;
    GLXContext ctx;
    Window root, win;
    XSetWindowAttributes swa;
    dpy = XOpenDisplay(0);
    if (!dpy) { msg("cannot open X display (is DISPLAY set?)"); return -1; }
    fbcs = glXChooseFBConfig(dpy, DefaultScreen(dpy), fb_attr, &n);
    if (!fbcs || n < 1) { msg("no GLX framebuffer config"); return -1; }
    for (i = 0; i < n; i++) {
        XVisualInfo *t = glXGetVisualFromFBConfig(dpy, fbcs[i]);
        if (t) {
            if (t->depth == 24) { vi = t; cfg = fbcs[i]; break; }
            XFree(t);
        }
    }
    if (!vi) { msg("no suitable visual"); return -1; }
    create_attribs = (PFNGLXCREATECONTEXTATTRIBSARBPROC)glXGetProcAddress((const GLubyte *)"glXCreateContextAttribsARB");
    ctx = create_attribs ? create_attribs(dpy, cfg, 0, True, ctx_attr) : glXCreateNewContext(dpy, cfg, GLX_RGBA_TYPE, 0, True);
    if (!ctx) { msg("cannot create GL context"); return -1; }
    root = RootWindow(dpy, vi->screen);
    swa.colormap = XCreateColormap(dpy, root, vi->visual, AllocNone);
    swa.border_pixel = 0;
    swa.event_mask = ExposureMask | StructureNotifyMask | KeyPressMask |
                     ButtonPressMask | ButtonReleaseMask | PointerMotionMask;
    win = XCreateWindow(dpy, root, 0, 0, (unsigned)w, (unsigned)h, 0, vi->depth,
                        InputOutput, vi->visual, CWColormap | CWBorderPixel | CWEventMask, &swa);
    if (!win) { msg("cannot create window"); return -1; }
    XStoreName(dpy, win, "vrmv4l - VRM face tracking");
    XMapWindow(dpy, win);
    XSync(dpy, False);
    if (glXMakeCurrent(dpy, win, ctx) == 0) { msg("glXMakeCurrent failed"); return -1; }
    msg("OpenGL %s / %s", glGetString(GL_VERSION), glGetString(GL_RENDERER));
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    *out_dpy = dpy; *out_win = win; *out_ctx = ctx;
    a->win_w = w; a->win_h = h;
    return 0;
}

#ifdef HAVE_VULKAN
/* SPIR-V (Vulkan 1.1, validated with spirv-val) for the VRM shader. */
static const unsigned char spv_vert[] __attribute__((unused)) = {
    0x03, 0x02, 0x23, 0x07, 0x00, 0x03, 0x01, 0x00, 0x00, 0x00, 0x07, 0x00, 0x2d, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x11, 0x00, 0x02, 0x00, 0x01, 0x00, 0x00, 0x00, 0x0e, 0x00, 0x03, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x0f, 0x00, 0x0c, 0x00, 0x00, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x6d, 0x61, 0x69, 0x6e, 0x00, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00, 
    0x07, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 0x02, 0x00, 0x00, 0x00, 
    0x1e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x1e, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 0x04, 0x00, 0x00, 0x00, 
    0x1e, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 0x05, 0x00, 0x00, 0x00, 
    0x1e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 0x06, 0x00, 0x00, 0x00, 
    0x1e, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 0x07, 0x00, 0x00, 0x00, 
    0x1e, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 0x08, 0x00, 0x00, 0x00, 
    0x1e, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x47, 0x00, 0x03, 0x00, 0x09, 0x00, 0x00, 0x00, 
    0x02, 0x00, 0x00, 0x00, 0x48, 0x00, 0x05, 0x00, 0x09, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
    0x23, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x48, 0x00, 0x05, 0x00, 0x09, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x23, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x48, 0x00, 0x05, 0x00, 
    0x09, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 
    0x48, 0x00, 0x04, 0x00, 0x09, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 
    0x48, 0x00, 0x05, 0x00, 0x09, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 
    0x10, 0x00, 0x00, 0x00, 0x48, 0x00, 0x04, 0x00, 0x09, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x05, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x22, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x21, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x13, 0x00, 0x02, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x21, 0x00, 0x03, 0x00, 
    0x0c, 0x00, 0x00, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x16, 0x00, 0x03, 0x00, 0x0d, 0x00, 0x00, 0x00, 
    0x20, 0x00, 0x00, 0x00, 0x15, 0x00, 0x04, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x17, 0x00, 0x04, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x0d, 0x00, 0x00, 0x00, 
    0x02, 0x00, 0x00, 0x00, 0x17, 0x00, 0x04, 0x00, 0x10, 0x00, 0x00, 0x00, 0x0d, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x17, 0x00, 0x04, 0x00, 0x11, 0x00, 0x00, 0x00, 0x0d, 0x00, 0x00, 0x00, 
    0x04, 0x00, 0x00, 0x00, 0x18, 0x00, 0x04, 0x00, 0x12, 0x00, 0x00, 0x00, 0x11, 0x00, 0x00, 0x00, 
    0x04, 0x00, 0x00, 0x00, 0x1e, 0x00, 0x04, 0x00, 0x09, 0x00, 0x00, 0x00, 0x12, 0x00, 0x00, 0x00, 
    0x12, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x13, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 
    0x09, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x13, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 
    0x02, 0x00, 0x00, 0x00, 0x2b, 0x00, 0x04, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x14, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x2b, 0x00, 0x04, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x15, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x2b, 0x00, 0x04, 0x00, 0x0d, 0x00, 0x00, 0x00, 0x16, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x80, 0x3f, 0x2b, 0x00, 0x04, 0x00, 0x0d, 0x00, 0x00, 0x00, 0x17, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x18, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x0f, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x19, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x10, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x1a, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x0f, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x1b, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x10, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x11, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x1d, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 
    0x12, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x19, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x19, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x18, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x1a, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x1b, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x1b, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x36, 0x00, 0x05, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x0c, 0x00, 0x00, 0x00, 0xf8, 0x00, 0x02, 0x00, 0x1e, 0x00, 0x00, 0x00, 
    0x3d, 0x00, 0x04, 0x00, 0x10, 0x00, 0x00, 0x00, 0x1f, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 
    0x3d, 0x00, 0x04, 0x00, 0x10, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x3d, 0x00, 0x04, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x21, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 
    0x50, 0x00, 0x05, 0x00, 0x11, 0x00, 0x00, 0x00, 0x22, 0x00, 0x00, 0x00, 0x1f, 0x00, 0x00, 0x00, 
    0x16, 0x00, 0x00, 0x00, 0x50, 0x00, 0x05, 0x00, 0x11, 0x00, 0x00, 0x00, 0x23, 0x00, 0x00, 0x00, 
    0x20, 0x00, 0x00, 0x00, 0x17, 0x00, 0x00, 0x00, 0x41, 0x00, 0x05, 0x00, 0x1d, 0x00, 0x00, 0x00, 
    0x24, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x14, 0x00, 0x00, 0x00, 0x3d, 0x00, 0x04, 0x00, 
    0x12, 0x00, 0x00, 0x00, 0x25, 0x00, 0x00, 0x00, 0x24, 0x00, 0x00, 0x00, 0x41, 0x00, 0x05, 0x00, 
    0x1d, 0x00, 0x00, 0x00, 0x26, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x15, 0x00, 0x00, 0x00, 
    0x3d, 0x00, 0x04, 0x00, 0x12, 0x00, 0x00, 0x00, 0x27, 0x00, 0x00, 0x00, 0x26, 0x00, 0x00, 0x00, 
    0x91, 0x00, 0x05, 0x00, 0x11, 0x00, 0x00, 0x00, 0x28, 0x00, 0x00, 0x00, 0x25, 0x00, 0x00, 0x00, 
    0x22, 0x00, 0x00, 0x00, 0x3e, 0x00, 0x03, 0x00, 0x08, 0x00, 0x00, 0x00, 0x28, 0x00, 0x00, 0x00, 
    0x91, 0x00, 0x05, 0x00, 0x11, 0x00, 0x00, 0x00, 0x29, 0x00, 0x00, 0x00, 0x27, 0x00, 0x00, 0x00, 
    0x23, 0x00, 0x00, 0x00, 0x4f, 0x00, 0x08, 0x00, 0x10, 0x00, 0x00, 0x00, 0x2a, 0x00, 0x00, 0x00, 
    0x29, 0x00, 0x00, 0x00, 0x29, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x02, 0x00, 0x00, 0x00, 0x3e, 0x00, 0x03, 0x00, 0x06, 0x00, 0x00, 0x00, 0x2a, 0x00, 0x00, 0x00, 
    0x91, 0x00, 0x05, 0x00, 0x11, 0x00, 0x00, 0x00, 0x2b, 0x00, 0x00, 0x00, 0x27, 0x00, 0x00, 0x00, 
    0x22, 0x00, 0x00, 0x00, 0x4f, 0x00, 0x08, 0x00, 0x10, 0x00, 0x00, 0x00, 0x2c, 0x00, 0x00, 0x00, 
    0x2b, 0x00, 0x00, 0x00, 0x2b, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x02, 0x00, 0x00, 0x00, 0x3e, 0x00, 0x03, 0x00, 0x07, 0x00, 0x00, 0x00, 0x2c, 0x00, 0x00, 0x00, 
    0x3e, 0x00, 0x03, 0x00, 0x05, 0x00, 0x00, 0x00, 0x21, 0x00, 0x00, 0x00, 0xfd, 0x00, 0x01, 0x00, 
    0x38, 0x00, 0x01, 0x00, 
};
#define SPV_VERT_SIZE 1156

static const unsigned char spv_frag[] __attribute__((unused)) = {
    0x03, 0x02, 0x23, 0x07, 0x00, 0x03, 0x01, 0x00, 0x00, 0x00, 0x07, 0x00, 0x4e, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x11, 0x00, 0x02, 0x00, 0x01, 0x00, 0x00, 0x00, 0x0b, 0x00, 0x06, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x47, 0x4c, 0x53, 0x4c, 0x2e, 0x73, 0x74, 0x64, 0x2e, 0x34, 0x35, 0x30, 
    0x00, 0x00, 0x00, 0x00, 0x0e, 0x00, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x0f, 0x00, 0x08, 0x00, 0x04, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x6d, 0x61, 0x69, 0x6e, 
    0x00, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 
    0x10, 0x00, 0x03, 0x00, 0x02, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x1e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 
    0x04, 0x00, 0x00, 0x00, 0x1e, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 
    0x05, 0x00, 0x00, 0x00, 0x1e, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 
    0x06, 0x00, 0x00, 0x00, 0x22, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x47, 0x00, 0x04, 0x00, 
    0x06, 0x00, 0x00, 0x00, 0x21, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x47, 0x00, 0x03, 0x00, 
    0x07, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x48, 0x00, 0x05, 0x00, 0x07, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x23, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x48, 0x00, 0x05, 0x00, 
    0x07, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x23, 0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00, 
    0x48, 0x00, 0x05, 0x00, 0x07, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0x23, 0x00, 0x00, 0x00, 
    0x1c, 0x00, 0x00, 0x00, 0x48, 0x00, 0x05, 0x00, 0x07, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x23, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x48, 0x00, 0x05, 0x00, 0x07, 0x00, 0x00, 0x00, 
    0x04, 0x00, 0x00, 0x00, 0x23, 0x00, 0x00, 0x00, 0x24, 0x00, 0x00, 0x00, 0x13, 0x00, 0x02, 0x00, 
    0x08, 0x00, 0x00, 0x00, 0x21, 0x00, 0x03, 0x00, 0x09, 0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 
    0x16, 0x00, 0x03, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x15, 0x00, 0x04, 0x00, 
    0x0b, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x14, 0x00, 0x02, 0x00, 
    0x0c, 0x00, 0x00, 0x00, 0x17, 0x00, 0x04, 0x00, 0x0d, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 
    0x02, 0x00, 0x00, 0x00, 0x17, 0x00, 0x04, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x17, 0x00, 0x04, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 
    0x04, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x10, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x0d, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x11, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x0e, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x12, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x0f, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x10, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x11, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x12, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x19, 0x00, 0x09, 0x00, 0x13, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1b, 0x00, 0x03, 0x00, 0x14, 0x00, 0x00, 0x00, 
    0x13, 0x00, 0x00, 0x00, 0x20, 0x00, 0x04, 0x00, 0x15, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
    0x14, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x04, 0x00, 0x15, 0x00, 0x00, 0x00, 0x06, 0x00, 0x00, 0x00, 
    0x00, 0x00, 0x00, 0x00, 0x1e, 0x00, 0x07, 0x00, 0x07, 0x00, 0x00, 0x00, 0x0f, 0x00, 0x00, 0x00, 
    0x0e, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x0b, 0x00, 0x00, 0x00, 
    0x20, 0x00, 0x04, 0x00, 0x16, 0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 
    0x3b, 0x00, 0x04, 0x00, 0x16, 0x00, 0x00, 0x00, 0x17, 0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 
    0x20, 0x00, 0x04, 0x00, 0x18, 0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0x0f, 0x00, 0x00, 0x00, 
    0x20, 0x00, 0x04, 0x00, 0x19, 0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0x0e, 0x00, 0x00, 0x00, 
    0x20, 0x00, 0x04, 0x00, 0x1a, 0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 
    0x20, 0x00, 0x04, 0x00, 0x1b, 0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0x0b, 0x00, 0x00, 0x00, 
    0x2b, 0x00, 0x04, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
    0x2b, 0x00, 0x04, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x1d, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x2b, 0x00, 0x04, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x1e, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 
    0x2b, 0x00, 0x04, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x1f, 0x00, 0x00, 0x00, 0x03, 0x00, 0x00, 0x00, 
    0x2b, 0x00, 0x04, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 
    0x2b, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x21, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x3f, 
    0x2b, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x22, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
    0x2b, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x23, 0x00, 0x00, 0x00, 0x52, 0xb8, 0x1e, 0x3f, 
    0x2b, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x24, 0x00, 0x00, 0x00, 0x66, 0x66, 0x26, 0x3f, 
    0x2b, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x25, 0x00, 0x00, 0x00, 0xde, 0x54, 0xb4, 0x3e, 
    0x2b, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x26, 0x00, 0x00, 0x00, 0x36, 0xb0, 0x0d, 0x3f, 
    0x2b, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x27, 0x00, 0x00, 0x00, 0xa4, 0x36, 0x41, 0x3f, 
    0x2c, 0x00, 0x06, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x28, 0x00, 0x00, 0x00, 0x25, 0x00, 0x00, 0x00, 
    0x26, 0x00, 0x00, 0x00, 0x27, 0x00, 0x00, 0x00, 0x36, 0x00, 0x05, 0x00, 0x08, 0x00, 0x00, 0x00, 
    0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x09, 0x00, 0x00, 0x00, 0xf8, 0x00, 0x02, 0x00, 
    0x29, 0x00, 0x00, 0x00, 0x3d, 0x00, 0x04, 0x00, 0x0d, 0x00, 0x00, 0x00, 0x2a, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x3d, 0x00, 0x04, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x2b, 0x00, 0x00, 0x00, 
    0x04, 0x00, 0x00, 0x00, 0x3d, 0x00, 0x04, 0x00, 0x14, 0x00, 0x00, 0x00, 0x2c, 0x00, 0x00, 0x00, 
    0x06, 0x00, 0x00, 0x00, 0x57, 0x00, 0x05, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x2d, 0x00, 0x00, 0x00, 
    0x2c, 0x00, 0x00, 0x00, 0x2a, 0x00, 0x00, 0x00, 0x41, 0x00, 0x05, 0x00, 0x18, 0x00, 0x00, 0x00, 
    0x2e, 0x00, 0x00, 0x00, 0x17, 0x00, 0x00, 0x00, 0x1c, 0x00, 0x00, 0x00, 0x3d, 0x00, 0x04, 0x00, 
    0x0f, 0x00, 0x00, 0x00, 0x2f, 0x00, 0x00, 0x00, 0x2e, 0x00, 0x00, 0x00, 0x85, 0x00, 0x05, 0x00, 
    0x0f, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00, 0x2d, 0x00, 0x00, 0x00, 0x2f, 0x00, 0x00, 0x00, 
    0x41, 0x00, 0x05, 0x00, 0x19, 0x00, 0x00, 0x00, 0x31, 0x00, 0x00, 0x00, 0x17, 0x00, 0x00, 0x00, 
    0x1d, 0x00, 0x00, 0x00, 0x3d, 0x00, 0x04, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x32, 0x00, 0x00, 0x00, 
    0x31, 0x00, 0x00, 0x00, 0x41, 0x00, 0x05, 0x00, 0x1a, 0x00, 0x00, 0x00, 0x33, 0x00, 0x00, 0x00, 
    0x17, 0x00, 0x00, 0x00, 0x1e, 0x00, 0x00, 0x00, 0x3d, 0x00, 0x04, 0x00, 0x0a, 0x00, 0x00, 0x00, 
    0x34, 0x00, 0x00, 0x00, 0x33, 0x00, 0x00, 0x00, 0x41, 0x00, 0x05, 0x00, 0x1b, 0x00, 0x00, 0x00, 
    0x35, 0x00, 0x00, 0x00, 0x17, 0x00, 0x00, 0x00, 0x1f, 0x00, 0x00, 0x00, 0x3d, 0x00, 0x04, 0x00, 
    0x0b, 0x00, 0x00, 0x00, 0x36, 0x00, 0x00, 0x00, 0x35, 0x00, 0x00, 0x00, 0x41, 0x00, 0x05, 0x00, 
    0x1b, 0x00, 0x00, 0x00, 0x37, 0x00, 0x00, 0x00, 0x17, 0x00, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00, 
    0x3d, 0x00, 0x04, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x38, 0x00, 0x00, 0x00, 0x37, 0x00, 0x00, 0x00, 
    0x51, 0x00, 0x05, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x39, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0xb8, 0x00, 0x05, 0x00, 0x0c, 0x00, 0x00, 0x00, 0x3a, 0x00, 0x00, 0x00, 
    0x39, 0x00, 0x00, 0x00, 0x34, 0x00, 0x00, 0x00, 0xaa, 0x00, 0x05, 0x00, 0x0c, 0x00, 0x00, 0x00, 
    0x3b, 0x00, 0x00, 0x00, 0x36, 0x00, 0x00, 0x00, 0x1d, 0x00, 0x00, 0x00, 0xa7, 0x00, 0x05, 0x00, 
    0x0c, 0x00, 0x00, 0x00, 0x3c, 0x00, 0x00, 0x00, 0x3a, 0x00, 0x00, 0x00, 0x3b, 0x00, 0x00, 0x00, 
    0xf7, 0x00, 0x03, 0x00, 0x3d, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xfa, 0x00, 0x04, 0x00, 
    0x3c, 0x00, 0x00, 0x00, 0x3e, 0x00, 0x00, 0x00, 0x3d, 0x00, 0x00, 0x00, 0xf8, 0x00, 0x02, 0x00, 
    0x3e, 0x00, 0x00, 0x00, 0xfc, 0x00, 0x01, 0x00, 0xf8, 0x00, 0x02, 0x00, 0x3d, 0x00, 0x00, 0x00, 
    0x4f, 0x00, 0x08, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x3f, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00, 
    0x30, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 
    0x0c, 0x00, 0x06, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 
    0x45, 0x00, 0x00, 0x00, 0x2b, 0x00, 0x00, 0x00, 0x94, 0x00, 0x05, 0x00, 0x0a, 0x00, 0x00, 0x00, 
    0x41, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00, 0x28, 0x00, 0x00, 0x00, 0xba, 0x00, 0x05, 0x00, 
    0x0c, 0x00, 0x00, 0x00, 0x42, 0x00, 0x00, 0x00, 0x41, 0x00, 0x00, 0x00, 0x22, 0x00, 0x00, 0x00, 
    0xa9, 0x00, 0x06, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x43, 0x00, 0x00, 0x00, 0x42, 0x00, 0x00, 0x00, 
    0x41, 0x00, 0x00, 0x00, 0x22, 0x00, 0x00, 0x00, 0x85, 0x00, 0x05, 0x00, 0x0a, 0x00, 0x00, 0x00, 
    0x44, 0x00, 0x00, 0x00, 0x43, 0x00, 0x00, 0x00, 0x24, 0x00, 0x00, 0x00, 0x81, 0x00, 0x05, 0x00, 
    0x0a, 0x00, 0x00, 0x00, 0x45, 0x00, 0x00, 0x00, 0x23, 0x00, 0x00, 0x00, 0x44, 0x00, 0x00, 0x00, 
    0xaa, 0x00, 0x05, 0x00, 0x0c, 0x00, 0x00, 0x00, 0x46, 0x00, 0x00, 0x00, 0x38, 0x00, 0x00, 0x00, 
    0x1d, 0x00, 0x00, 0x00, 0xa9, 0x00, 0x06, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x47, 0x00, 0x00, 0x00, 
    0x46, 0x00, 0x00, 0x00, 0x21, 0x00, 0x00, 0x00, 0x45, 0x00, 0x00, 0x00, 0x50, 0x00, 0x06, 0x00, 
    0x0e, 0x00, 0x00, 0x00, 0x48, 0x00, 0x00, 0x00, 0x47, 0x00, 0x00, 0x00, 0x47, 0x00, 0x00, 0x00, 
    0x47, 0x00, 0x00, 0x00, 0x85, 0x00, 0x05, 0x00, 0x0e, 0x00, 0x00, 0x00, 0x49, 0x00, 0x00, 0x00, 
    0x3f, 0x00, 0x00, 0x00, 0x48, 0x00, 0x00, 0x00, 0x85, 0x00, 0x05, 0x00, 0x0e, 0x00, 0x00, 0x00, 
    0x4a, 0x00, 0x00, 0x00, 0x32, 0x00, 0x00, 0x00, 0x3f, 0x00, 0x00, 0x00, 0x81, 0x00, 0x05, 0x00, 
    0x0e, 0x00, 0x00, 0x00, 0x4b, 0x00, 0x00, 0x00, 0x49, 0x00, 0x00, 0x00, 0x4a, 0x00, 0x00, 0x00, 
    0x51, 0x00, 0x05, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x4c, 0x00, 0x00, 0x00, 0x30, 0x00, 0x00, 0x00, 
    0x03, 0x00, 0x00, 0x00, 0x50, 0x00, 0x05, 0x00, 0x0f, 0x00, 0x00, 0x00, 0x4d, 0x00, 0x00, 0x00, 
    0x4b, 0x00, 0x00, 0x00, 0x4c, 0x00, 0x00, 0x00, 0x3e, 0x00, 0x03, 0x00, 0x05, 0x00, 0x00, 0x00, 
    0x4d, 0x00, 0x00, 0x00, 0xfd, 0x00, 0x01, 0x00, 0x38, 0x00, 0x01, 0x00, 
};
#define SPV_FRAG_SIZE 1692

/* 13. Optional Vulkan renderer (Intel ANV or any Vulkan 1.1 device). */
#include <X11/Xlib.h>
#define VK_NO_PROTOTYPES 1
#include <vulkan/vulkan.h>
#include <vulkan/vulkan_xlib.h>
#include <dlfcn.h>

#define VK_FUNCS(X) \
X(vkCreateInstance) X(vkEnumeratePhysicalDevices) X(vkGetPhysicalDeviceProperties) \
X(vkGetPhysicalDeviceQueueFamilyProperties) X(vkGetPhysicalDeviceMemoryProperties) \
X(vkCreateDevice) X(vkGetDeviceQueue) X(vkCreateXlibSurfaceKHR) \
X(vkGetPhysicalDeviceSurfaceFormatsKHR) X(vkGetPhysicalDeviceSurfaceCapabilitiesKHR) \
X(vkCreateSwapchainKHR) X(vkGetSwapchainImagesKHR) X(vkAcquireNextImageKHR) \
X(vkQueuePresentKHR) X(vkCreateShaderModule) X(vkCreateRenderPass) \
X(vkCreateImageView) X(vkCreateFramebuffer) X(vkCreateCommandPool) \
X(vkAllocateCommandBuffers) X(vkBeginCommandBuffer) X(vkEndCommandBuffer) \
X(vkCmdBeginRenderPass) X(vkCmdEndRenderPass) X(vkCmdBindPipeline) \
X(vkCmdBindVertexBuffers) X(vkCmdBindIndexBuffer) X(vkCmdBindDescriptorSets) \
X(vkCmdPushConstants) X(vkCmdDrawIndexed) X(vkCmdSetViewport) X(vkCmdSetScissor) \
X(vkCreatePipelineLayout) X(vkCreateGraphicsPipelines) \
X(vkCreateDescriptorSetLayout) X(vkCreateDescriptorPool) X(vkAllocateDescriptorSets) \
X(vkUpdateDescriptorSets) X(vkCreateBuffer) X(vkGetBufferMemoryRequirements) \
X(vkAllocateMemory) X(vkBindBufferMemory) X(vkMapMemory) X(vkUnmapMemory) \
X(vkCreateImage) X(vkGetImageMemoryRequirements) X(vkBindImageMemory) \
X(vkCreateSampler) X(vkCreateSemaphore) X(vkCreateFence) X(vkWaitForFences) \
X(vkResetFences) X(vkQueueSubmit) X(vkDeviceWaitIdle) X(vkCmdPipelineBarrier)

#define VK_DECL(n) PFN_##n n;
typedef struct {
    void *lib;
    PFN_vkGetInstanceProcAddr GetInstanceProcAddr;
    VK_FUNCS(VK_DECL)
    int ok;
    VkInstance instance;
    VkPhysicalDevice gpu;
    VkDevice dev;
    VkQueue queue;
    unsigned fam;
    char name[256];
} vk_t;
static vk_t VK;

static const char *vk_msg(VkResult r) {
    switch (r) {
    case VK_SUCCESS: return "ok";
    case VK_ERROR_INCOMPATIBLE_DRIVER: return "no Vulkan ICD installed";
    case VK_ERROR_INITIALIZATION_FAILED: return "initialisation failed";
    case VK_ERROR_EXTENSION_NOT_PRESENT: return "extension missing";
    case VK_ERROR_DEVICE_LOST: return "device lost";
    case VK_ERROR_OUT_OF_HOST_MEMORY: return "out of host memory";
    default: return "VkResult error";
    }
}

static void *vk_igpa(VkInstance i, const char *n) { return (void *)VK.GetInstanceProcAddr(i, n); }
#define VK_LD(n) VK.n = (PFN_##n)vk_igpa(VK.instance, #n); if (VK.n == 0) { msg("vulkan: missing %s", #n); return -1; }

static int vk_probe(void) {
    VkApplicationInfo ai;
    VkInstanceCreateInfo ic;
    const char *ext[2];
    uint32_t nd = 0;
    VkPhysicalDevice *dv = 0;
    VkResult r;
    int best = -1;
    memset(&VK, 0, sizeof(VK));
    VK.lib = dlopen("libvulkan.so.1", RTLD_NOW | RTLD_LOCAL);
    if (VK.lib == 0) VK.lib = dlopen("libvulkan.so", RTLD_NOW | RTLD_LOCAL);
    if (VK.lib == 0) { msg("vulkan: libvulkan not found; using OpenGL"); return -1; }
    VK.GetInstanceProcAddr = (PFN_vkGetInstanceProcAddr)dlsym(VK.lib, "vkGetInstanceProcAddr");
    if (VK.GetInstanceProcAddr == 0) { msg("vulkan: bad loader"); return -1; }
    VK.vkCreateInstance = (PFN_vkCreateInstance)vk_igpa(0, "vkCreateInstance");
    if (VK.vkCreateInstance == 0) { msg("vulkan: no vkCreateInstance"); return -1; }
    memset(&ai, 0, sizeof(ai));
    ai.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
    ai.pApplicationName = "vrmv4l";
    ai.apiVersion = VK_API_VERSION_1_1;
    memset(&ic, 0, sizeof(ic));
    ic.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
    ic.pApplicationInfo = &ai;
    ext[0] = VK_KHR_SURFACE_EXTENSION_NAME;
    ext[1] = VK_KHR_XLIB_SURFACE_EXTENSION_NAME;
    ic.enabledExtensionCount = 2;
    ic.ppEnabledExtensionNames = ext;
    r = VK.vkCreateInstance(&ic, 0, &VK.instance);
    if (r != VK_SUCCESS) { msg("vulkan: vkCreateInstance: %s; using OpenGL", vk_msg(r)); return -1; }
    VK_LD(vkEnumeratePhysicalDevices)
    VK_LD(vkGetPhysicalDeviceProperties)
    VK_LD(vkGetPhysicalDeviceQueueFamilyProperties)
    VK_LD(vkGetPhysicalDeviceMemoryProperties)
    VK_LD(vkCreateDevice)
    VK_LD(vkGetDeviceQueue)
    r = VK.vkEnumeratePhysicalDevices(VK.instance, &nd, 0);
    if (r != VK_SUCCESS || nd == 0) { msg("vulkan: no physical devices"); return -1; }
    dv = xcalloc(nd, sizeof(*dv));
    VK.vkEnumeratePhysicalDevices(VK.instance, &nd, dv);
    {   unsigned i;
        for (i = 0; i < nd; i++) {
            VkPhysicalDeviceProperties pr;
            VK.vkGetPhysicalDeviceProperties(dv[i], &pr);
            if (pr.vendorID == 0x8086) { best = (int)i; break; }
            if (best < 0) best = (int)i;
        }
    }
    free(dv);
    if (best < 0) { msg("vulkan: no device"); return -1; }
    r = VK.vkEnumeratePhysicalDevices(VK.instance, &nd, 0);
    dv = xcalloc(nd, sizeof(*dv));
    VK.vkEnumeratePhysicalDevices(VK.instance, &nd, dv);
    VK.gpu = dv[best];
    free(dv);
    {   VkPhysicalDeviceProperties pr;
        VK.vkGetPhysicalDeviceProperties(VK.gpu, &pr);
        snprintf(VK.name, sizeof(VK.name), "%s", pr.deviceName);
        msg("vulkan: %s (vendor 0x%04x, api %u.%u.%u)", pr.deviceName, pr.vendorID,
            VK_VERSION_MAJOR(pr.apiVersion), VK_VERSION_MINOR(pr.apiVersion), VK_VERSION_PATCH(pr.apiVersion));
    }
    {   VkQueueFamilyProperties *qf = 0;
        uint32_t nq = 0, i; int fam = -1;
        VK.vkGetPhysicalDeviceQueueFamilyProperties(VK.gpu, &nq, 0);
        qf = xcalloc(nq ? nq : 1, sizeof(*qf));
        VK.vkGetPhysicalDeviceQueueFamilyProperties(VK.gpu, &nq, qf);
        for (i = 0; i < nq; i++) if (qf[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) { fam = (int)i; break; }
        free(qf);
        if (fam < 0) { msg("vulkan: no graphics queue"); return -1; }
        VK.fam = (unsigned)fam;
    }
    {   float prio = 1.0f;
        VkDeviceQueueCreateInfo qc;
        VkDeviceCreateInfo dc;
        const char *dext[1];
        memset(&qc, 0, sizeof(qc));
        qc.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
        qc.queueFamilyIndex = VK.fam;
        qc.queueCount = 1;
        qc.pQueuePriorities = &prio;
        dext[0] = VK_KHR_SWAPCHAIN_EXTENSION_NAME;
        memset(&dc, 0, sizeof(dc));
        dc.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
        dc.queueCreateInfoCount = 1;
        dc.pQueueCreateInfos = &qc;
        dc.enabledExtensionCount = 1;
        dc.ppEnabledExtensionNames = dext;
        r = VK.vkCreateDevice(VK.gpu, &dc, 0, &VK.dev);
        if (r != VK_SUCCESS) { msg("vulkan: vkCreateDevice: %s", vk_msg(r)); return -1; }
        VK.vkGetDeviceQueue(VK.dev, VK.fam, 0, &VK.queue);
    }
    VK.ok = 1;
    return 0;
}

#endif

static int arg_match(const char *arg, const char *name) {
    return strcmp(arg, name) == 0;
}

int main(int argc, char **argv) {
    app_t app;
    const char *model = 0;
    const char *camera = "/dev/video0";
    int cam_w = 640, cam_h = 480;
    int use_camera = 1, use_tracking = 1;
    int face_only = 0;
    int test_track = 0;
#ifdef HAVE_VULKAN
    int want_vk = 0;
#endif
    int win_w = 900, win_h = 700;
    Display *dpy = 0;
    Window win = 0;
    GLXContext ctx = 0;
    int running = 1, i;
    double fps_timer = 0;
    int fps_frames = 0;
    memset(&app, 0, sizeof(app));
    for (i = 1; i < argc; i++) {
        if (arg_match(argv[i], "--help") || arg_match(argv[i], "-h")) {
            fputs(USAGE, stdout);
            return 0;
        } else if (arg_match(argv[i], "--model") && i + 1 < argc) {
            model = argv[++i];
        } else if (arg_match(argv[i], "--camera") && i + 1 < argc) {
            camera = argv[++i];
        } else if (arg_match(argv[i], "--width") && i + 1 < argc) {
            cam_w = atoi(argv[++i]);
        } else if (arg_match(argv[i], "--height") && i + 1 < argc) {
            cam_h = atoi(argv[++i]);
        } else if (arg_match(argv[i], "--verify")) {
            return verify_face_gate() ? 1 : 0;
        } else if (arg_match(argv[i], "--test-track")) {
            test_track = 1;
            { const char *tm = getenv("VRMV4L_TEST_MOVE"); if (tm) test_track = atoi(tm); }
#ifdef HAVE_VULKAN
        } else if (arg_match(argv[i], "--vulkan")) {
            want_vk = 1;
#endif
        } else if (arg_match(argv[i], "--no-camera")) {
            use_camera = 0; use_tracking = 0;
        } else if (arg_match(argv[i], "--no-track")) {
            use_tracking = 0;
        } else if (arg_match(argv[i], "--faceonly")) {
            face_only = 1;
        } else if (argv[i][0] == 45) {
            fprintf(stderr, "vrmv4l: unknown option %s (try --help)\n", argv[i]);
            return 2;
        } else if (!model) {
            model = argv[i];
        }
    }
    if (!model) {
        fprintf(stderr, "vrmv4l: --model <file.vrm> is required\n\n");
        fputs(USAGE, stderr);
        return 2;
    }
    app.g = gltf_load(model);
    msg("model: %s (%s, vrm %d), %d nodes, %d meshes",
        app.g->vrm.title, app.g->path, app.g->vrm.version, app.g->node_count, app.g->mesh_count);
#ifdef HAVE_VULKAN
    if (want_vk) {
        if (vk_probe() == 0) msg("renderer: Vulkan 1.1 (%s)", VK.name);
        else msg("renderer: OpenGL (no Vulkan device found)");
    }
#endif
    if (glx_init(&app, &dpy, &win, &ctx, win_w, win_h) != 0) die("cannot initialise OpenGL");
    renderer_init();
    app.textures = tex_load_all(app.g, &app.ntex);
    msg("textures: %d", app.ntex);
    pose_reset(&app.pose);
    app.pose.face_only = face_only;
    app.face_only = face_only;
    track_init(&app.track);
    app.tracking = use_tracking || (test_track != 0);
    app.show_cam = 1;
    app.show_hud = 1;
    app.show_overlay = 0;
    (void)test_track;
    app.yaw = 0.0f; app.pitch = 0.05f; app.dist = 0.62f;
    app.cam.fd = -1;
    /* --test-track drives the tracker from a synthetic frame, so the real
     * camera must stay closed: otherwise the live loop would overwrite the
     * synthetic face box and expression values on every frame, and the HUD
     * would report whatever the room actually contains. */
    if (test_track != 0) use_camera = 0;
    if (use_camera) {
        if (cam_open(&app.cam, camera, cam_w, cam_h) != 0) {
            msg("continuing without camera");
            app.tracking = 0;
        }
    }
    { /* initial skinning so the bounds are known */
        gltf_apply_pose(app.g, &app.pose);
        gltf_collect_weights(app.g, &app.pose);
        gltf_relax_springs(app.g, 0.016f);
        gltf_skin_all(app.g);
        if (app.g->bounds_ready) {
            float hgt = app.g->bmax.y - app.g->bmin.y;
            float rad = 0.5f * fmaxf(hgt, fmaxf(app.g->bmax.x - app.g->bmin.x, app.g->bmax.z - app.g->bmin.z));
            app.dist = rad / sinf(0.75f * 0.5f) * 1.15f;
            if (app.face_only) app.dist = app_faceonly_distance(&app);
            else if (app.dist > 0.85f) app.dist = 0.85f; /* face focused by default */
            app.pitch = 0.05f;
        }
    }
    if (test_track == 2) {
        /* stability test: a moving synthetic face must not make features jump */
        int W = 320, H = 240, f, x, y;
        float prev[4] = {0, 0, 0, 0};
        float maxjump = 0;
        app.cam.width = W; app.cam.height = H;
        app.cam.gray = xmalloc((size_t)W * H);
        app.cam.rgb = xmalloc((size_t)W * H * 3);
        memset(&app.track, 0, sizeof(app.track));
        for (f = 0; f < 60; f++) {
            int ox = 160 + (int)(26.0f * sinf(f * 0.22f));
            int oy = 120 + (int)(12.0f * sinf(f * 0.15f));
            int sc = 88 + (int)(5.0f * sinf(f * 0.10f));
            for (y = 0; y < H; y++) for (x = 0; x < W; x++) {
                int i = y * W + x;
                float dx = (x - ox) / (float)sc, dy = (y - oy) / (float)(sc * 1.33f);
                int inside = (dx * dx + dy * dy) < 1.0f;
                int dark = 0;
                if (inside) {
                    if ((abs(x - (ox - 32)) < 14 && abs(y - (oy - 20)) < 7) ||
                        (abs(x - (ox + 32)) < 14 && abs(y - (oy - 20)) < 7)) dark = 1;
                    if (abs(x - ox) < 30 && abs(y - (oy + 60)) < 9) dark = 1;
                }
                app.cam.rgb[i * 3] = dark ? 30 : (inside ? 210 : 40);
                app.cam.rgb[i * 3 + 1] = dark ? 30 : (inside ? 170 : 45);
                app.cam.rgb[i * 3 + 2] = dark ? 30 : (inside ? 140 : 50);
                app.cam.gray[i] = dark ? 30 : (inside ? 180 : 40);
            }
            app.track.cx = ox / (float)W;
            app.track.cy = oy / (float)H;
            app.track.w = 2.0f * sc / (float)W;
            app.track.h = 2.66f * sc / (float)H;
            track_update(&app.track, app.cam.gray, W, H, 1);
            {
                float cur[4]; float j = 0; int q;
                cur[0] = app.track.eye[0][0]; cur[1] = app.track.eye[0][1];
                cur[2] = app.track.mouth[0]; cur[3] = app.track.mouth[1];
                if (f > 3) for (q = 0; q < 4; q++) { float d = fabsf(cur[q] - prev[q]); if (d > j) j = d; }
                if (j > maxjump) maxjump = j;
                for (q = 0; q < 4; q++) prev[q] = cur[q];
            }
        }
        msg("test-move: max step %.3f (face width %.3f) eyes (%.2f,%.2f)(%.2f,%.2f) mouth (%.2f,%.2f)",
            maxjump, app.track.w, app.track.eye[0][0], app.track.eye[0][1],
            app.track.eye[1][0], app.track.eye[1][1], app.track.mouth[0], app.track.mouth[1]);
        app.track.cx = 0.5f; app.track.cy = 0.5f; app.track.w = 0.55f; app.track.h = 0.73f;
        track_update(&app.track, app.cam.gray, W, H, 1);
        app.show_overlay = 1;
    }
    if (test_track == 1) {
        /* synthetic camera frame for validating the tracker without a device */
        int W = 320, H = 240, x, y;
        float bx, by, bw, bh;
        app.cam.width = W; app.cam.height = H;
        app.cam.gray = xmalloc((size_t)W * H);
        app.cam.rgb = xmalloc((size_t)W * H * 3);
        for (y = 0; y < H; y++) for (x = 0; x < W; x++) {
            int i = y * W + x, r, g, b;
            float dx = (x - 160.0f) / 44.0f, dy = (y - 112.0f) / 58.0f;
            int inside = (dx * dx + dy * dy) < 1.0f;
            if (inside)            { r = 214; g = 176; b = 148; }
            else if (y >= 170)     { r = 34;  g = 38;  b = 44; }
            else                   { r = 38;  g = 42;  b = 48; }
            if (abs(x - 140) < 7 && abs(y - 88) < 4) { r = 30; g = 28; b = 26; }
            if (abs(x - 179) < 7 && abs(y - 88) < 4) { r = 30; g = 28; b = 26; }
            if (abs(x - 160) < 12 && abs(y - 123) < 5) { r = 30; g = 28; b = 26; }
            app.cam.rgb[i * 3] = (unsigned char)r;
            app.cam.rgb[i * 3 + 1] = (unsigned char)g;
            app.cam.rgb[i * 3 + 2] = (unsigned char)b;
            app.cam.gray[i] = (unsigned char)(0.299f * r + 0.587f * g + 0.114f * b);
        }
        app.cam.have_frame = 1;
        if (kf_find_face(app.cam.rgb, app.cam.gray, W, H, &bx, &by, &bw, &bh)) {
            msg("test: face box %.2f %.2f %.2f %.2f", bx, by, bw, bh);
            app.track.cx = bx + bw * 0.5f; app.track.cy = by + bh * 0.5f;
            app.track.w = bw; app.track.h = bh;
            app.track.confirm = 8;
        } else msg("test: no face box");
        /* face_ok drives the HUD status, so the synthetic path has to set it
         * too or the HUD reports "no face" while a face is clearly tracked. */
        app.face_ok = (app.track.confirm >= 3);
        track_update(&app.track, app.cam.gray, W, H, 1);
        msg("test: eyes=%d mouth=%d eyeL=%.2f eyeR=%.2f mouthOpen=%.2f wide=%.2f",
            app.track.eyes_found, app.track.mouth_found, app.track.eye_score[0],
            app.track.eye_score[1], app.track.mouth_open, app.track.mouth_wide);
        track_to_pose(&app.track, &app.pose, 0.2f, app.mouth_hist, 8);
        msg("test: blinkL=%.2f aa=%.2f yaw=%.2f pitch=%.2f",
            app.pose.expr[EX_BLINK_L], app.pose.expr[EX_AA], app.track.yaw, app.track.pitch);
        app.show_overlay = 1;
    }
    app.t_start = now_sec();
    app.t_last = app.t_start;
    fps_timer = app.t_start;
    XInitThreads();
    while (running) {
        double now = now_sec();
        float dt = (float)(now - app.t_last);
        if (dt > 0.1f) dt = 0.1f;
        if (dt < 0.0001f) dt = 0.0001f;
        app.t_last = now;
        while (XPending(dpy)) {
            XEvent ev;
            XNextEvent(dpy, &ev);
            if (ev.type == ConfigureNotify) {
                app.win_w = ev.xconfigure.width;
                app.win_h = ev.xconfigure.height;
            } else if (ev.type == KeyPress) {
                KeySym ks = XLookupKeysym(&ev.xkey, 0);
                if (ks == XK_Escape || ks == XK_q || ks == XK_Q) running = 0;
                else if (ks == XK_h || ks == XK_H) app.show_hud = !app.show_hud;
                else if (ks == XK_t || ks == XK_T) app.show_overlay = !app.show_overlay;
                else if (ks == XK_c || ks == XK_C) app.show_cam = !app.show_cam;
                else if (ks == XK_r || ks == XK_R) {
                    app.yaw = 0; app.pitch = 0.06f;
                    if (app.face_only) app.dist = app_faceonly_distance(&app);
                    else if (app.g->bounds_ready) app.dist = (app.g->bmax.y - app.g->bmin.y) * 0.72f;
                }
            } else if (ev.type == ButtonPress) {
                if (ev.xbutton.button == Button1) {
                    app.drag = 1; app.last_mx = ev.xbutton.x; app.last_my = ev.xbutton.y;
                } else if (ev.xbutton.button == Button4) {
                    app.dist *= 0.92f; if (app.dist < 0.05f) app.dist = 0.05f;
                } else if (ev.xbutton.button == Button5) {
                    app.dist *= 1.08f; if (app.dist > 20.0f) app.dist = 20.0f;
                }
            } else if (ev.type == ButtonRelease) {
                if (ev.xbutton.button == Button1) app.drag = 0;
            } else if (ev.type == MotionNotify) {
                if (app.drag) {
                    int dx = ev.xmotion.x - app.last_mx;
                    int dy = ev.xmotion.y - app.last_my;
                    app.yaw -= dx * 0.008f;
                    app.pitch += dy * 0.006f;
                    if (app.pitch > 1.3f) app.pitch = 1.3f;
                    if (app.pitch < -1.3f) app.pitch = -1.3f;
                    app.last_mx = ev.xmotion.x; app.last_my = ev.xmotion.y;
                }
            } else if (ev.type == ClientMessage) {
                running = 0;
            }
        }
        /* camera update and tracking */
        if (app.cam.fd >= 0) {
            if (cam_grab(&app.cam, app.cam.width, app.cam.height) == 0 && app.tracking) {
                float bx, by, bw, bh;
                int found = kf_find_face(app.cam.rgb, app.cam.gray,
                                         app.cam.width, app.cam.height,
                                         &bx, &by, &bw, &bh);
                int ok = track_confirm(&app.track, found);
                app.face_ok = ok;
                if (ok) {
                    app.track.cx = track_smooth(app.track.cx, bx + bw * 0.5f, 10.0f, dt);
                    app.track.cy = track_smooth(app.track.cy, by + bh * 0.5f, 10.0f, dt);
                    app.track.w = track_smooth(app.track.w, bw, 8.0f, dt);
                    app.track.h = track_smooth(app.track.h, bh, 8.0f, dt);
                    track_update(&app.track, app.cam.gray, app.cam.width, app.cam.height, 1);
                } else {
                    track_update(&app.track, app.cam.gray, app.cam.width, app.cam.height, 0);
                }
                track_to_pose(&app.track, &app.pose, dt, app.mouth_hist, 8);
            }
        } else if (test_track) {
            /* keep the synthetic pose */
        } else {
            /* no camera: gentle idle motion */
            static double t0 = -1;
            if (t0 < 0) t0 = now;
            {
                float tt = (float)(now - t0);
                app.pose.head_rot = quat_axis_angle(v3(0, 1, 0), sinf(tt * 0.6f) * 0.18f);
                app.pose.expr[EX_BLINK_L] = app.pose.expr[EX_BLINK_R] = 0;
                if (fmod(now, 3.0) < 0.12) { app.pose.expr[EX_BLINK_L] = 1.0f; app.pose.expr[EX_BLINK_R] = 1.0f; }
                app.pose.expr[EX_HAPPY] = 0.25f + 0.15f * sinf(tt * 0.8f);
            }
        }
        /* pose -> vertex buffers */
        gltf_apply_pose(app.g, &app.pose);
        gltf_collect_weights(app.g, &app.pose);
        gltf_relax_springs(app.g, dt);
        gltf_skin_all(app.g);
        glViewport(0, 0, app.win_w, app.win_h);
        glClearColor(0.07f, 0.08f, 0.10f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        {
            mat4 vp;
            vec3 c;
            app_view_matrix(&app, &vp, &c);
            gltf_draw(app.g, app.textures, app.ntex, vp, 1);
        }
        if (app.cam.fd >= 0) cam_upload(&app.cam, app.cam.width, app.cam.height);
        glDisable(GL_DEPTH_TEST);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        app_draw_overlay(&app);
        app_hud(&app, app.tracking ? (app.face_ok ? "tracking face" : "no face") : "idle");
        glEnable(GL_DEPTH_TEST);
        glXSwapBuffers(dpy, win);
        app.frames++;
        fps_frames++;
        if (now - fps_timer > 0.5) {
            app.fps = fps_frames / (now - fps_timer);
            msg("fps %.1f", app.fps);
            fps_frames = 0;
            fps_timer = now;
        }
    }
    if (app.cam.fd >= 0) cam_close(&app.cam);
    glXMakeCurrent(dpy, None, 0);
    glXDestroyContext(dpy, ctx);
    XDestroyWindow(dpy, win);
    XCloseDisplay(dpy);
    return 0;
}

/*
 * ===========================================================================
 * Build
 * ===========================================================================
 *
 *   gcc -O2 -o vrmv4l vrmv4l.c -lGL -lX11 -lm
 *   gcc -O2 -DHAVE_VULKAN -o vrmv4l vrmv4l.c -lGL -lX11 -ldl -lm   # + Vulkan
 *   g++ -O2 -o vrmv4l vrmv4l.cpp -lGL -lX11 -lm
 *
 * The source is plain C99 that also compiles as C++ (g++ needs
 * -fpermissive as well); the .c / .cpp suffix only selects the language.
 *
 * Requirements: OpenGL 3.3 core (GLX), Xlib and libm.  PNG/JPEG decoding
 * and the basic-Latin HUD font are included directly in this file.
 *
 * Run:
 *   ./vrmv4l --help
 *   ./vrmv4l --model model/bha2r.vrm              # VRM 1.0
 *   ./vrmv4l --model model/quu.vrm               # VRM 0.x
 *   ./vrmv4l --model model/bha2r.vrm --no-camera # no webcam
 *
 * Drag with the left mouse button to orbit the avatar, use the wheel to zoom.
 * Keys: H toggles the HUD, T the tracking overlay, C the camera preview,
 * R resets the view, Q / ESC quits.
 * ===========================================================================
 */
