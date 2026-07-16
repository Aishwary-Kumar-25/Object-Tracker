import cv2


def create_csrt_tracker():
    """
    Creates a CSRT tracker while supporting different OpenCV versions.
    """

    # Newer OpenCV installations
    if hasattr(cv2, "TrackerCSRT_create"):
        return cv2.TrackerCSRT_create()

    # Some OpenCV versions keep trackers inside cv2.legacy
    if hasattr(cv2, "legacy") and hasattr(cv2.legacy, "TrackerCSRT_create"):
        return cv2.legacy.TrackerCSRT_create()

    raise RuntimeError(
        "CSRT tracker is unavailable.\n"
        "Install it using:\n"
        "pip uninstall opencv-python opencv-contrib-python -y\n"
        "pip install opencv-contrib-python"
    )


# Open the default webcam
video_capture = cv2.VideoCapture(0)

if not video_capture.isOpened():
    print("Error: Could not open webcam.")
    raise SystemExit


# Read the first frame
ret, frame = video_capture.read()

if not ret or frame is None:
    print("Error: Could not read the first frame.")
    video_capture.release()
    raise SystemExit


# Let the user manually select exactly one object
bounding_box = cv2.selectROI(
    "Select Object",
    frame,
    showCrosshair=True,
    fromCenter=False
)

cv2.destroyWindow("Select Object")


# selectROI returns (0, 0, 0, 0) when selection is cancelled.
# selectROI returns an array of coordinates in the following format
#[top-left, top-right, width of rectange, height of rectangle]
x, y, w, h = [int(value) for value in bounding_box]

if w == 0 or h == 0:
    print("No object was selected.")
    video_capture.release()
    cv2.destroyAllWindows()
    raise SystemExit


# Create and initialize one CSRT tracker
tracker = create_csrt_tracker()
tracker.init(frame, bounding_box)

print("Tracking started.")
print("Press Q to quit.")
print("Press R to select the object again.")


while True:
    ret, frame = video_capture.read()

    if not ret or frame is None:
        print("Error: Could not read frame.")
        break

    # Update the location of the selected object
    success, bounding_box = tracker.update(frame)

    if success:
        x, y, w, h = [int(value) for value in bounding_box]

        # Calculate the centre of the bounding box
        center_x = x + w // 2            #using floor division
        center_y = y + h // 2

        # Draw only one bounding box
        cv2.rectangle(
            frame,
            (x, y),
            (x + w, y + h),
            (0, 255, 0),
            2
        )

        # Draw a point at the object's centre
        cv2.circle(
            frame,
            (center_x, center_y),
            5,
            (0, 0, 255),
            -1
        )

        # Display coordinates on the video
        coordinate_text = (
            f"Center: ({center_x}, {center_y})  "
            f"Width: {w}"
        )

        cv2.putText(
            frame,
            coordinate_text,
            (20, 35),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 255, 0),
            2
        )

        # Output values frame-by-frame
        print(
            f"X = {center_x}, "
            f"Y = {center_y}, "
            f"w = {w}"
        )

    else:
        cv2.putText(
            frame,
            "Tracking lost - press R to select again",
            (20, 35),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (0, 0, 255),
            2
        )

    cv2.imshow("CSRT Single Object Tracker", frame)

    key = cv2.waitKey(1) & 0xFF

    # Quit
    if key == ord("q"):
        break

    # Manually reselect the object
    elif key == ord("r"):
        new_box = cv2.selectROI(
            "Select Object",
            frame,
            showCrosshair=True,
            fromCenter=False
        )

        cv2.destroyWindow("Select Object")

        new_x, new_y, new_w, new_h = [
            int(value) for value in new_box
        ]

        if new_w > 0 and new_h > 0:
            tracker = create_csrt_tracker()
            tracker.init(frame, new_box)
            print("Tracker reinitialized.")


video_capture.release()
cv2.destroyAllWindows()