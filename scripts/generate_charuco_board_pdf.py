#!/usr/bin/env python3
import cv2
import numpy as np
import argparse
from PIL import Image, ImageDraw, ImageFont
from reportlab.lib.pagesizes import A4
from reportlab.pdfgen import canvas
from reportlab.lib.utils import ImageReader
from reportlab.lib.units import mm, inch
from reportlab.platypus import Table, TableStyle
from reportlab.lib import colors
import io
import os

def generate_charuco_board_pdf(
    squares_x=4,
    squares_y=6,
    square_mm=46.0,
    marker_mm=35.0,
    dpi=300,
    output_file="charuco_board_with_instructions.pdf"
):
    """
    Generate a PDF with ChArUco board and detailed instructions
    """
    # A4 dimensions
    a4_width_mm, a4_height_mm = 210, 297
    a4_width_pt, a4_height_pt = A4
    
    # Create PDF
    pdf = canvas.Canvas(output_file, pagesize=A4)
    
    # ============ PAGE 1: ChArUco Board ============
    # Generate ChArUco board
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    board = cv2.aruco.CharucoBoard(
        (squares_x, squares_y),
        square_mm/1000.0,
        marker_mm/1000.0,
        aruco_dict
    )
    
    # Calculate board pixel size for high quality
    board_w_px = int((squares_x * square_mm) / 25.4 * dpi)
    board_h_px = int((squares_y * square_mm) / 25.4 * dpi)
    
    # Generate board image
    board_img = board.generateImage((board_w_px, board_h_px), marginSize=0, borderBits=1)
    
    # Convert to PIL Image
    board_pil = Image.fromarray(board_img)
    
    # Calculate position to center on page
    board_w_pt = squares_x * square_mm * 72 / 25.4
    board_h_pt = squares_y * square_mm * 72 / 25.4
    x_offset = (a4_width_pt - board_w_pt) / 2
    y_offset = (a4_height_pt - board_h_pt) / 2
    
    # Draw board on PDF
    img_buffer = io.BytesIO()
    board_pil.save(img_buffer, format='PNG')
    img_buffer.seek(0)
    pdf.drawImage(ImageReader(img_buffer), x_offset, y_offset, board_w_pt, board_h_pt)
    
    # No text on first page - clean board only
    
    # Add corner markers for cutting guides
    pdf.setStrokeColor(colors.red)
    pdf.setLineWidth(0.5)
    # Top-left corner mark
    pdf.line(x_offset-5, y_offset+board_h_pt, x_offset-15, y_offset+board_h_pt)
    pdf.line(x_offset, y_offset+board_h_pt+5, x_offset, y_offset+board_h_pt+15)
    # Top-right corner mark
    pdf.line(x_offset+board_w_pt+5, y_offset+board_h_pt, x_offset+board_w_pt+15, y_offset+board_h_pt)
    pdf.line(x_offset+board_w_pt, y_offset+board_h_pt+5, x_offset+board_w_pt, y_offset+board_h_pt+15)
    
    # ============ PAGE 2: Instructions ============
    pdf.showPage()
    
    # Title
    pdf.setFont("Helvetica-Bold", 20)
    pdf.drawCentredString(a4_width_pt/2, a4_height_pt - 40, "Calibration Instructions")
    
    # Board Specifications
    pdf.setFont("Helvetica-Bold", 14)
    pdf.drawString(40, a4_height_pt - 80, "Board Specifications:")
    
    pdf.setFont("Helvetica", 11)
    specs_y = a4_height_pt - 100
    specs = [
        f"• Grid Size: {squares_x} x {squares_y} squares",
        f"• Square Size: {square_mm} mm",
        f"• ArUco Marker Size: {marker_mm} mm",
        f"• Dictionary: DICT_4X4_50",
        f"• Total Board Size: {squares_x * square_mm} x {squares_y * square_mm} mm"
    ]
    for spec in specs:
        pdf.drawString(60, specs_y, spec)
        specs_y -= 20
    
    # Coordinate System
    pdf.setFont("Helvetica-Bold", 14)
    pdf.drawString(40, specs_y - 20, "Coordinate System:")
    
    # Draw coordinate diagram
    diagram_x = 80
    diagram_y = specs_y - 120
    diagram_size = 80
    
    # Draw board rectangle
    pdf.setStrokeColor(colors.black)
    pdf.setLineWidth(2)
    pdf.rect(diagram_x, diagram_y, diagram_size * 5/7, diagram_size)
    
    # Draw origin point (bottom-left corner)
    pdf.setFillColor(colors.red)
    pdf.circle(diagram_x, diagram_y, 3, fill=1)
    pdf.setFillColor(colors.black)
    pdf.setFont("Helvetica", 10)
    pdf.drawString(diagram_x - 20, diagram_y - 10, "Origin (0,0)")

    # Draw axes
    pdf.setStrokeColor(colors.red)
    pdf.setLineWidth(2)
    # X axis
    pdf.line(diagram_x, diagram_y, diagram_x + 40, diagram_y)
    pdf.drawString(diagram_x + 45, diagram_y - 5, "X →")
    # Y axis (upward)
    pdf.line(diagram_x, diagram_y, diagram_x, diagram_y + 40)
    pdf.drawString(diagram_x - 15, diagram_y + 45, "Y ↑")
    # Z axis (out of page)
    pdf.line(diagram_x, diagram_y, diagram_x + 20, diagram_y + 20)
    pdf.drawString(diagram_x + 25, diagram_y + 20, "Z ⊙")

    pdf.setStrokeColor(colors.black)
    pdf.setFont("Helvetica", 11)
    pdf.drawString(60, diagram_y - 20, "• Origin: Bottom-left corner of the board")
    pdf.drawString(60, diagram_y - 40, "• X-axis: Rightward (along 4 squares)")
    pdf.drawString(60, diagram_y - 60, "• Y-axis: Upward (along 6 squares)")
    pdf.drawString(60, diagram_y - 80, "• Z-axis: Out from board surface (right-hand rule)")
    
    # Placement Instructions
    pdf.setFont("Helvetica-Bold", 14)
    placement_y = diagram_y - 120
    pdf.drawString(40, placement_y, "Board Placement for Base Calibration:")
    
    pdf.setFont("Helvetica", 11)
    placement_y -= 25
    instructions = [
        "1. Mount the printed board on a rigid flat surface (foam board, acrylic, etc.)",
        "2. Place the board at a fixed, measurable position relative to robot base",
        "3. Recommended placement:",
        "   • Distance: 40-60 cm in front of robot",
        "   • Height: 10-20 cm above ground (on a table/stand)",
        "   • Orientation: Board facing the cameras directly",
    ]
    for inst in instructions:
        pdf.drawString(60, placement_y, inst)
        placement_y -= 20
    
    # Measurement Guide
    pdf.setFont("Helvetica-Bold", 14)
    measure_y = placement_y - 20
    pdf.drawString(40, measure_y, "Measurement Guide (from base_link to board origin):")
    
    # Draw robot-board diagram
    robot_x = 300
    robot_y = measure_y - 100
    
    # Robot base
    pdf.setLineWidth(1)
    pdf.setStrokeColor(colors.blue)
    pdf.rect(robot_x, robot_y, 40, 40)
    pdf.drawString(robot_x + 5, robot_y + 20, "Robot")
    
    # Board
    pdf.setStrokeColor(colors.black)
    pdf.rect(robot_x + 100, robot_y + 10, 30, 20)
    pdf.drawString(robot_x + 100, robot_y - 5, "Board")
    
    # Measurement arrows
    pdf.setStrokeColor(colors.red)
    # X measurement
    pdf.line(robot_x + 40, robot_y + 20, robot_x + 100, robot_y + 20)
    pdf.drawString(robot_x + 60, robot_y + 25, "X")
    
    # Y measurement  
    pdf.line(robot_x + 20, robot_y, robot_x + 20, robot_y - 20)
    pdf.drawString(robot_x + 10, robot_y - 25, "Y")
    
    # Z measurement
    pdf.setStrokeColor(colors.green)
    pdf.line(robot_x + 115, robot_y + 30, robot_x + 115, robot_y + 50)
    pdf.drawString(robot_x + 120, robot_y + 40, "Z")
    
    pdf.setStrokeColor(colors.black)
    pdf.setFont("Helvetica", 11)
    measure_text_y = robot_y - 50
    pdf.drawString(60, measure_text_y, "• board_x: Forward distance from base_link to board origin (meters)")
    pdf.drawString(60, measure_text_y - 20, "• board_y: Left/right offset from base_link centerline (meters)")
    pdf.drawString(60, measure_text_y - 40, "• board_z: Height of board origin above base_link (meters)")
    pdf.drawString(60, measure_text_y - 60, "• board_roll, pitch, yaw: Board orientation (degrees)")
    
    # Usage Example
    pdf.setFont("Helvetica-Bold", 12)
    example_y = measure_text_y - 90
    pdf.drawString(40, example_y, "Example Command:")
    
    pdf.setFont("Courier", 9)
    pdf.setFillColor(colors.grey)
    command = [
        "ros2 launch dual_camera_system charuco_calibration.launch.py mode:=base \\",
        "  board_x:=0.5 board_y:=0.0 board_z:=0.1 \\",
        "  board_roll:=0.0 board_pitch:=0.0 board_yaw:=0.0"
    ]
    cmd_y = example_y - 20
    for cmd in command:
        pdf.drawString(60, cmd_y, cmd)
        cmd_y -= 15
    
    # Footer
    pdf.setFillColor(colors.black)
    pdf.setFont("Helvetica-Oblique", 9)
    pdf.drawCentredString(a4_width_pt/2, 30, "Ensure accurate measurements for successful calibration!")
    
    # Save PDF
    pdf.save()
    
    print(f"PDF saved to: {output_file}")
    print(f"Board specifications:")
    print(f"  - Grid: {squares_x}x{squares_y} squares")
    print(f"  - Square size: {square_mm}mm")
    print(f"  - Marker size: {marker_mm}mm")
    print(f"  - Dictionary: DICT_4X4_50")
    print(f"\nPrint the PDF at 100% scale without any adjustments!")
    
    return output_file

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Generate ChArUco calibration board PDF with instructions")
    parser.add_argument("--squares-x", type=int, default=4, help="Number of squares in X")
    parser.add_argument("--squares-y", type=int, default=6, help="Number of squares in Y")
    parser.add_argument("--square-size", type=float, default=46.0, help="Square size in mm")
    parser.add_argument("--marker-size", type=float, default=35.0, help="Marker size in mm")
    parser.add_argument("--dpi", type=int, default=300, help="DPI for board generation")
    parser.add_argument("--output", type=str, default="charuco_board_with_instructions.pdf", 
                       help="Output PDF filename")
    
    args = parser.parse_args()
    
    generate_charuco_board_pdf(
        squares_x=args.squares_x,
        squares_y=args.squares_y,
        square_mm=args.square_size,
        marker_mm=args.marker_size,
        dpi=args.dpi,
        output_file=args.output
    )