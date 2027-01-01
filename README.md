# Image-AVIF

AVIF still-image reader, writer and thumbnail provider for the InfiltratorOS Image v1 interface on amd64 Linux. The provider reads AVIF items, decodes the AV1 data and returns straight ARGB surfaces. Its shared object has no runtime library imports. It does not launch a helper process or load a second codec.

## Scope

The reader supports a primary AV1 still image in a single extent, including tiled AV1 frames, 8-, 10- and 12-bit samples, monochrome and 4:2:0, 4:2:2 or 4:4:4 colour, lossless transforms, palette prediction, within-picture block copy, weighted quantisation, deblocking, directional enhancement and both AV1 restoration filters. A separate monochrome alpha item can supply transparency. The output surface is 8 bits per channel. The provider handles full and limited ranges and common colour matrices. Rotation and mirroring are applied on output.

This release targets still pictures. It does not play sequences, assemble derived HEIF grids, combine multiple extents or layers, apply clean aperture crops, tone-map HDR, or process ICC profiles. Segmentation, applied film grain, super-resolution, premultiplied alpha and timed sequences are outside this release. The input limit is 128 MiB and the picture limit is 64 megapixels (64 × 1024 × 1024). Padded frame storage is also bounded.

## Saving pictures

The Image v1 writer produces a lossless 8-bit still picture. It codes the original colour channels as full-range 4:4:4 AV1 with the identity colour matrix. When the surface contains transparency, a second monochrome AV1 item carries unassociated alpha. The writer uses reversible 4 × 4 transforms, adaptive entropy coding and uniform tiles. No additional codec is required.

The writer preserves the supplied 8-bit pixels exactly. It does not reproduce source metadata, high-bit-depth samples or animation. The maximum encoded size is 128 MiB.

## Install and test

Both the portable package and the native installer install only `/System/Resources/DataTypes/Images/image-avif.so`. Run the released installer with `--help` for build options. Open Image Viewer's file requester and press **F5** to refresh the folder.

Run `make check` with GCC or Clang. The check loads the module through the public interface, tests real images and exact round trips including transparency and a multi-tile frame, checks the decoded pixels and rejects unwanted ELF dependencies. The test fixtures are AVIF conversions of the InfiltratorOS Image-PNG coastline and palette fixtures. They stay in the source tree.

## Format references

The implementation uses the [AV1 Image File Format](https://aomediacodec.github.io/av1-avif/) and [AV1 Bitstream and Decoding Process](https://aomediacodec.github.io/av1-spec/). The numeric tables for entropy decoding, scan order, fixed-point transforms and quantisation are derived from the normative values in that specification. No external decoder source is bundled.

Licensed under GPL-3.0-or-later. See LICENSE.

The release uses local image fixtures to verify decoding and package contents. The native installer reports missing build tools without installing other packages.

The package and provider ID are both `image-avif`. Both installers put `image-avif.so` in the existing Images directory.
