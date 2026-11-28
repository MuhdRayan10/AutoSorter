import os
import urllib.request
from pathlib import Path

from dotenv import load_dotenv


# Find the folder containing camera_capture.py.
PROJECT_DIR = Path(__file__).resolve().parent

# Load .env from that folder.
load_dotenv(PROJECT_DIR / ".env")

SNAPSHOT_URL = os.getenv("CALORA_ADDRESS")

if not SNAPSHOT_URL:
    raise ValueError(
        "CALORA_ADDRESS is missing. Add it to the .env file."
    )


def capture_image(filename="part.jpg"):
    # Create AutoSorter/captures if it doesn't exist.
    captures_dir = PROJECT_DIR / "captures"
    captures_dir.mkdir(exist_ok=True)

    image_path = captures_dir / filename

    # Ask Camlora for the current image.
    with urllib.request.urlopen(SNAPSHOT_URL, timeout=10) as response:
        content_type = response.headers.get_content_type()

        if content_type != "image/jpeg":
            raise ValueError(
                f"Expected a JPEG image, but received {content_type}. "
                "Check that CALORA_ADDRESS ends in /shot.jpg."
            )

        image_bytes = response.read()

    # Save the image on the Mac.
    with open(image_path, "wb") as image_file:
        image_file.write(image_bytes)

    return image_path


if __name__ == "__main__":
    image_path = capture_image()
    print(f"Image saved to {image_path}")