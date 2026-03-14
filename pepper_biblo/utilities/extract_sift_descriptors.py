#!/usr/bin/env python3
"""
extract_sift_descriptors.py
---------------------------
Extracts SIFT keypoints and descriptors from each book cover image in
the 'resource/book_covers/' folder and saves them as .npy files inside
'resource/sift_descriptors/'.

Output per image (example for 'Le_Bon_Gros_Geant.jpg'):
    sift_descriptors/
        Le_Bon_Gros_Geant_keypoints.npy    Nx7 array (pt.x, pt.y, size, angle, response, octave, class_id)
        Le_Bon_Gros_Geant_descriptors.npy   Nx128 array (SIFT descriptor vectors)

Format rationale:
    • .npy (NumPy binary) is used instead of pickle for safety and cross-platform
      compatibility.  It stores only raw numeric arrays with no executable code,
      so it works reliably on Pepper's embedded Python/NAOqi environment.
    • Keypoints are serialized as a numeric matrix because cv2.KeyPoint objects
      are not directly serializable.

Usage:
    python3 extract_sift_descriptors.py
    (Run from anywhere  paths are resolved relative to this script.)
"""

import os
import sys
import numpy as np
import cv2

# ---------------------------------------------------------------------------
# Pillow is used ONLY as a fallback to handle image formats that OpenCV
# cannot decode natively (.avif).
# ---------------------------------------------------------------------------
try:
    from PIL import Image
    HAS_PILLOW = True
    # Enable AVIF support if the plugin is installed
    try:
        import pillow_avif  
    except ImportError:
        pass
except ImportError:
    HAS_PILLOW = False


# ---------------------------------------------------------------------------
#  Path resolution
# ---------------------------------------------------------------------------
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PACKAGE_ROOT = os.path.dirname(SCRIPT_DIR)                      
BOOK_COVERS_DIR = os.path.join(PACKAGE_ROOT, 'resource', 'book_covers')
SIFT_OUTPUT_DIR = os.path.join(PACKAGE_ROOT, 'resource', 'sift_descriptors')

# Supported image extensions
IMAGE_EXTENSIONS = {'.jpg', '.jpeg', '.png', '.bmp', '.tiff', '.tif',
                    '.webp', '.avif', '.pgm', '.ppm'}


def load_image_as_gray(image_path: str) -> np.ndarray:
    """Load an image file and return it as a grayscale NumPy array.
    """
    img = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
    if img is not None:
        return img

    # Fallback: try Pillow for the format (.avif)
    if HAS_PILLOW:
        try:
            pil_img = Image.open(image_path).convert('L')   # grayscale
            return np.array(pil_img, dtype=np.uint8)
        except Exception as exc:
            raise RuntimeError(
                f"Pillow also failed to open '{image_path}': {exc}"
            ) from exc

    raise RuntimeError(
        f"Cannot open '{image_path}'. OpenCV failed and Pillow is not "
        f"installed. Install it with:  pip install Pillow pillow-avif-plugin"
    )


def keypoints_to_array(keypoints: list) -> np.ndarray:
    """Convert a list of cv2.KeyPoint objects to an Nx7 NumPy float64 array.

    Columns: [x, y, size, angle, response, octave, class_id]
    """
    if not keypoints:
        return np.empty((0, 7), dtype=np.float64)

    rows = []
    for kp in keypoints:
        rows.append([
            kp.pt[0],       # x
            kp.pt[1],       # y
            kp.size,         # scale
            kp.angle,        # orientation (degrees)
            kp.response,     # detector response strength
            float(kp.octave),
            float(kp.class_id),
        ])
    return np.array(rows, dtype=np.float64)


def array_to_keypoints(arr: np.ndarray) -> list:
    """Reconstruct a list of cv2.KeyPoint from an Nx7 array.

    This is the inverse of keypoints_to_array()  useful when 
    to match descriptors using cv2.FlannBasedMatcher.
    """
    keypoints = []
    for row in arr:
        kp = cv2.KeyPoint(
            x=float(row[0]),
            y=float(row[1]),
            size=float(row[2]),
            angle=float(row[3]),
            response=float(row[4]),
            octave=int(row[5]),
            class_id=int(row[6]),
        )
        keypoints.append(kp)
    return keypoints


def extract_and_save(image_path: str, output_dir: str) -> None:
    """Extract SIFT features from one image and save to *output_dir*.

    Produces two files per image:
        <stem>_keypoints.npy    Nx7 float64
        <stem>_descriptors.npy  Nx128 uint8
    """
    stem = os.path.splitext(os.path.basename(image_path))[0]

    # 1. Load
    gray = load_image_as_gray(image_path)
    print(f"  Loaded: {os.path.basename(image_path)}  "
          f"({gray.shape[1]}x{gray.shape[0]} px)")

    # 2. Detect + Compute with a limit on features
    # SIFT by default extracts EVERYTHING. We limit to the top 1500 strongest features
    # so very large/textured images don't overpower the matcher with noise.
    sift = cv2.SIFT_create(nfeatures=1500)
    keypoints, descriptors = sift.detectAndCompute(gray, None)

    if descriptors is None:
        print(f"  ⚠  No keypoints found in '{os.path.basename(image_path)}'. "
              "Saving empty arrays.")
        descriptors = np.empty((0, 128), dtype=np.float32)

    # 3. Convert keypoints to serializable array
    kp_array = keypoints_to_array(keypoints)

    # 4. Save  (descriptors kept as float32 SIFT's native precision)
    kp_path = os.path.join(output_dir, f"{stem}_keypoints.npy")
    desc_path = os.path.join(output_dir, f"{stem}_descriptors.npy")

    np.save(kp_path, kp_array)
    np.save(desc_path, descriptors)

    print(f"  ✓ {len(keypoints)} keypoints  →  {os.path.basename(kp_path)}")
    print(f"  ✓ descriptors {descriptors.shape}  →  {os.path.basename(desc_path)}")


# ---------------------------------------------------------------------------
#  Main
# ---------------------------------------------------------------------------
def main() -> int:
    print("=" * 60)
    print("  SIFT Descriptor Extraction pepper_biblo")
    print("=" * 60)

    # Validate input directory
    if not os.path.isdir(BOOK_COVERS_DIR):
        print(f"\n✗ Book covers directory not found:\n  {BOOK_COVERS_DIR}")
        return 1

    # Create output directory if needed
    os.makedirs(SIFT_OUTPUT_DIR, exist_ok=True)

    # Gather image files
    image_files = sorted([
        f for f in os.listdir(BOOK_COVERS_DIR)
        if os.path.splitext(f)[1].lower() in IMAGE_EXTENSIONS
    ])

    if not image_files:
        print(f"\n✗ No image files found in:\n  {BOOK_COVERS_DIR}")
        return 1

    print(f"\nFound {len(image_files)} image(s) in book_covers/:\n")

    # Process each image
    for fname in image_files:
        full_path = os.path.join(BOOK_COVERS_DIR, fname)
        try:
            extract_and_save(full_path, SIFT_OUTPUT_DIR)
        except Exception as exc:
            print(f"  ✗ ERROR processing '{fname}': {exc}")
        print()

    print(f"Descriptors saved to:\n  {SIFT_OUTPUT_DIR}")
    print("=" * 60)
    return 0


if __name__ == '__main__':
    sys.exit(main())
