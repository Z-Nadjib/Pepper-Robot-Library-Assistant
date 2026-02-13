import os
from PIL import Image
from torch.utils.data import Dataset


class BookDataset(Dataset):
    def __init__(self, root, transform=None):
        self.samples = []
        self.transform = transform

        classes = sorted(
            c for c in os.listdir(root) if os.path.isdir(os.path.join(root, c))
        )
        self.class_to_idx = {c: i for i, c in enumerate(classes)}

        for c in classes:
            class_dir = os.path.join(root, c)
            for img_name in os.listdir(class_dir):
                if not img_name.lower().endswith((".jpg", ".jpeg", ".png", ".bmp")):
                    continue
                path = os.path.join(class_dir, img_name)
                self.samples.append((path, self.class_to_idx[c]))

    def __len__(self):
        return len(self.samples)

    def __getitem__(self, idx):
        path, label = self.samples[idx]
        img = Image.open(path).convert("RGB")

        if self.transform:
            img = self.transform(img)

        return img, label
