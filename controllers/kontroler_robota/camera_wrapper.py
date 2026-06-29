from controller import Camera
import numpy as np


class CameraWrapper:
    def __init__(self, camera: Camera, timestep: int):
        self.camera = camera
        self.camera.enable(timestep)

        self.width = self.camera.getWidth()
        self.height = self.camera.getHeight()
        self.expected_length = self.width * self.height * 4

    def get_image(self) -> np.ndarray:
        image_bytes = self.camera.getImage()

        assert len(image_bytes) == self.expected_length, (
            f"Expected image length {self.expected_length}, "
            f"got {len(image_bytes)}"
        )

        image = np.frombuffer(image_bytes, dtype=np.uint8).reshape(
            (self.height, self.width, 4)
        ).copy()

        return image

    # alias, gdyby gdzieś został stary zapis getImage()
    def getImage(self) -> np.ndarray:
        return self.get_image()