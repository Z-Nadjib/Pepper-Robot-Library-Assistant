#!/usr/bin/env python3
"""
test_pc_camera_matcher.py
-------------------------
A simple OpenCV script that uses the PC's webcam to perform SIFT matching 
against the pre-computed book descriptors.

Usage:
    python3 utilities/test_pc_camera_matcher.py
    (Press 'q' or ESC to quit the camera window)
"""

import os
import sys
import cv2
import numpy as np

# Allow importing from the same directory/package
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PACKAGE_ROOT = os.path.dirname(SCRIPT_DIR)
sys.path.append(PACKAGE_ROOT)

from utilities.extract_sift_descriptors import array_to_keypoints, load_image_as_gray

BOOK_COVERS_DIR = os.path.join(PACKAGE_ROOT, 'resource', 'book_covers')
SIFT_OUTPUT_DIR = os.path.join(PACKAGE_ROOT, 'resource', 'sift_descriptors')

# Minimum good matches to consider the book "recognized"
MIN_MATCH_COUNT = 45  # Stricter absolute minimum

def load_book_database():
    """Loads all book descriptors, keypoints, and cover dimensions."""
    books = {}
    if not os.path.exists(SIFT_OUTPUT_DIR):
        print(f"Error: {SIFT_OUTPUT_DIR} not found.")
        return books

    for filename in os.listdir(SIFT_OUTPUT_DIR):
        if filename.endswith('_descriptors.npy'):
            stem = filename.replace('_descriptors.npy', '')
            
            kp_path = os.path.join(SIFT_OUTPUT_DIR, f"{stem}_keypoints.npy")
            des_path = os.path.join(SIFT_OUTPUT_DIR, filename)
            
            if not os.path.exists(kp_path):
                continue
                
            kp_array = np.load(kp_path)
            des = np.load(des_path)
            keypoints = array_to_keypoints(kp_array)
            
            # We need the original image dimension for Homography (drawing the 3D box)
            # Find the corresponding image file in the covers folder
            img_path = None
            for f in os.listdir(BOOK_COVERS_DIR):
                if f.startswith(stem) and os.path.isfile(os.path.join(BOOK_COVERS_DIR, f)):
                    img_path = os.path.join(BOOK_COVERS_DIR, f)
                    break
            
            h, w = 0, 0
            if img_path:
                try:
                    img = load_image_as_gray(img_path)
                    h, w = img.shape[:2]
                except Exception as e:
                    print(f"Warning: could not load {img_path} to get dimensions: {e}")
            
            books[stem] = {
                'keypoints': keypoints,
                'descriptors': des,
                'shape': (h, w)
            }
            print(f"  ✓ Loaded '{stem}': {len(keypoints)} keypoints.")
    return books

def main():
    print("=" * 60)
    print("  PC Camera SIFT Matcher Test")
    print("=" * 60)
    
    books = load_book_database()
    if not books:
        print("\n✗ No descriptors found. Please run utilities/extract_sift_descriptors.py first.")
        return 1
        
    # Initialize SIFT detector for the camera feed
    sift = cv2.SIFT_create()
    
    # Initialize FLANN-based matcher (faster and cleaner for SIFT)
    FLANN_INDEX_KDTREE = 1
    index_params = dict(algorithm=FLANN_INDEX_KDTREE, trees=5)
    search_params = dict(checks=50) 
    flann = cv2.FlannBasedMatcher(index_params, search_params)

    # Open PC Camera 
    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        print("\n✗ Error: Could not open webcam.")
        return 1

    print("\n[INFO] Starting camera... Position a book in front of the camera.")
    print("[INFO] Press 'q' or ESC to exit.")

    while True:
        ret, frame = cap.read()
        if not ret:
            print("Failed to grab frame. Exiting.")
            break
            
        gray_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        
        # 1. Detect SIFT features in the current camera frame
        scene_kps, scene_des = sift.detectAndCompute(gray_frame, None)
        
        best_book = None
        max_good_matches = 0
        best_good_matches_list = []
        
        if scene_des is not None and len(scene_des) > 0:
            # 2. Compare against all known books
            for book_name, book_data in books.items():
                book_kps = book_data['keypoints']
                book_des = book_data['descriptors']
                
                if book_des is None or len(book_des) == 0:
                    continue
                
                # KNN Matcher finds the 2 best matches for each descriptor
                try:
                    matches = flann.knnMatch(book_des, scene_des, k=2)
                except cv2.error:
                    continue
                
                # Apply Lowe's Ratio Test to filter out ambiguous matches
                # 0.65 (very strict). It means the best match must be significantly
                # closer than the second-best match. This kills random noise.
                good_matches = []
                for m_n in matches:
                    if len(m_n) != 2:
                        continue
                    m, n = m_n
                    if m.distance < 0.65 * n.distance:
                        good_matches.append(m)
                        
                if len(good_matches) > max_good_matches:
                    max_good_matches = len(good_matches)
                    best_book = book_name
                    best_good_matches_list = good_matches
                    
        # 3. Draw Homography (bounding box) if we have a solid recognition
        if best_book and max_good_matches >= MIN_MATCH_COUNT:
            book_data = books[best_book]
            
            # Extract point coordinates from the good matches
            src_pts = np.float32([ book_data['keypoints'][m.queryIdx].pt for m in best_good_matches_list ]).reshape(-1, 1, 2)
            dst_pts = np.float32([ scene_kps[m.trainIdx].pt for m in best_good_matches_list ]).reshape(-1, 1, 2)
            
            # Find the perspective transformation (calculates how the book is angled/rotated)
            H, mask = cv2.findHomography(src_pts, dst_pts, cv2.RANSAC, 5.0)
            
            if H is not None:
                h, w = book_data['shape']
                # Define the corners of the original book cover image
                pts = np.float32([ [0, 0], [0, h - 1], [w - 1, h - 1], [w - 1, 0] ]).reshape(-1, 1, 2)
                
                # Project the corners into the camera frame
                dst = cv2.perspectiveTransform(pts, H)
                
                # Check if the matched polygon is convex (filters out twisted, false-positive shapes)
                if cv2.isContourConvex(np.int32(dst)):
                    # Calculate the area of the polygon to filter out tiny false-positive specks
                    area = cv2.contourArea(np.int32(dst))
                    # Also check if the polygon is too huge (taking up the whole screen)
                    frame_area = frame.shape[0] * frame.shape[1]
                    
                    if 5000 < area < (frame_area * 0.9):
                        print(f"[RECOGNIZED] Book: {best_book:<20} Matches: {max_good_matches}")
                        # Draw the bounding polygon (green outline)
                        frame = cv2.polylines(frame, [np.int32(dst)], True, (0, 255, 0), 3, cv2.LINE_AA)
                        
                        # Get the top-left corner to put the text
                        top_left = np.int32(dst[0][0])
                        # Draw a nice background block for text to make it readable
                        text_bg_start = (top_left[0], top_left[1] - 45)
                        text_bg_end = (top_left[0] + 300, top_left[1] + 5)
                        cv2.rectangle(frame, text_bg_start, text_bg_end, (0, 0, 0), -1)
                        
                        cv2.putText(frame, best_book.replace('_', ' ').title(), (top_left[0] + 5, top_left[1] - 20), 
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2, cv2.LINE_AA)
                        cv2.putText(frame, f"Matches: {max_good_matches}", (top_left[0] + 5, top_left[1]), 
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 0), 1, cv2.LINE_AA)
        
        # Display the live video feed
        cv2.imshow("Book Recognition Test (Press 'q' or ESC to quit)", frame)
        
        # Handle keyboard input
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q') or key == 27:  # 27 is ESC key
            print("\n[INFO] Exiting...")
            break

    # Cleanup
    cap.release()
    cv2.destroyAllWindows()
    return 0

if __name__ == "__main__":
    sys.exit(main())
