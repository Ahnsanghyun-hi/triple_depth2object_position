#!/usr/bin/env python3
import cv2
import numpy as np
import argparse

def generate_charuco_board(
    squares_x=4,
    squares_y=6,
    square_mm=46.0,
    marker_mm=35.0,
    dpi=300,
    output_file="charuco_board.png"
):
    """
    Generate a ChArUco board for printing on A4 paper
    """
    # A4 paper dimensions
    a4_w_mm, a4_h_mm = 210, 297
    a4_w_px = int(a4_w_mm / 25.4 * dpi)
    a4_h_px = int(a4_h_mm / 25.4 * dpi)
    
    # ChArUco board definition
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    board = cv2.aruco.CharucoBoard(
        (squares_x, squares_y),
        square_mm/1000.0,  # Convert to meters
        marker_mm/1000.0,  # Convert to meters
        aruco_dict
    )
    
    # Calculate board pixel size
    board_w_px = int((squares_x * square_mm) / 25.4 * dpi)
    board_h_px = int((squares_y * square_mm) / 25.4 * dpi)
    
    # Create white A4 canvas
    img = np.full((a4_h_px, a4_w_px), 255, np.uint8)
    
    # Generate board image
    board_img = board.generateImage((board_w_px, board_h_px), marginSize=0, borderBits=1)
    
    # Center the board on A4 page
    y0 = (a4_h_px - board_h_px) // 2
    x0 = (a4_w_px - board_w_px) // 2
    img[y0:y0+board_h_px, x0:x0+board_w_px] = board_img
    
    # Add text information
    font = cv2.FONT_HERSHEY_SIMPLEX
    text_y = 50
    cv2.putText(img, f"ChArUco Board: {squares_x}x{squares_y}", (50, text_y), 
                font, 1.0, 0, 2)
    text_y += 40
    cv2.putText(img, f"Square: {square_mm}mm, Marker: {marker_mm}mm", (50, text_y), 
                font, 0.8, 0, 2)
    text_y += 35
    cv2.putText(img, f"Dictionary: DICT_4X4_50", (50, text_y), 
                font, 0.8, 0, 2)
    text_y += 35
    cv2.putText(img, "Print at 100% scale (no scaling)", (50, text_y), 
                font, 0.8, 0, 2)
    
    # Save the image
    cv2.imwrite(output_file, img)
    print(f"ChArUco board saved to: {output_file}")
    print(f"Board specifications:")
    print(f"  - Grid: {squares_x}x{squares_y} squares")
    print(f"  - Square size: {square_mm}mm")
    print(f"  - Marker size: {marker_mm}mm")
    print(f"  - Dictionary: DICT_4X4_50")
    print(f"  - DPI: {dpi}")
    print("\nIMPORTANT: Print at 100% scale without any scaling!")
    
    return board

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Generate ChArUco calibration board")
    parser.add_argument("--squares-x", type=int, default=4, help="Number of squares in X")
    parser.add_argument("--squares-y", type=int, default=6, help="Number of squares in Y")
    parser.add_argument("--square-size", type=float, default=46.0, help="Square size in mm")
    parser.add_argument("--marker-size", type=float, default=35.0, help="Marker size in mm")
    parser.add_argument("--dpi", type=int, default=300, help="DPI for printing")
    parser.add_argument("--output", type=str, default="charuco_board.png", help="Output filename")
    
    args = parser.parse_args()
    
    generate_charuco_board(
        squares_x=args.squares_x,
        squares_y=args.squares_y,
        square_mm=args.square_size,
        marker_mm=args.marker_size,
        dpi=args.dpi,
        output_file=args.output
    )