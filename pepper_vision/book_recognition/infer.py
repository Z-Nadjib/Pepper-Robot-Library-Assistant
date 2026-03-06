import sys
import cv2
import torch
import os
import torch.nn.functional as F
from PIL import Image
from torchvision import transforms
from torchvision.models import MobileNet_V2_Weights
from ultralytics import YOLO
from ament_index_python.packages import get_package_share_directory

from book_recognition.src.models.mobileNet import BookMobileNet
from book_recognition.src.utils import load_model, load_class_to_idx, idx_to_label


def find_class_id(names_dict, target="book"):
    for k, v in names_dict.items():
        if v == target:
            return int(k)
    return None


@torch.no_grad()
def classify_pil(clf, pil_img, transform, device):
    x = transform(pil_img).unsqueeze(0).to(device)
    logits = clf(x)
    probs = F.softmax(logits, dim=1)[0]
    conf, pred = probs.max(dim=0)
    return probs, float(conf.item()), int(pred.item())


def main():
    if len(sys.argv) < 2:
        print("Usage: python3 infer.py <image_path>")
        sys.exit(1)

    img_path = sys.argv[1]
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")

    # YOLO
    yolo = YOLO("yolov8s.pt") 
    book_id = find_class_id(yolo.model.names, "book")
    if book_id is None:
        raise RuntimeError("Classe 'book' introuvable dans ce modèle YOLO.")

    # Classifier 
    pkg_share = get_package_share_directory("pepper_vision")

    json_path = os.path.join(pkg_share, "book_recognition", "experiments", "exp_001", "class_to_idx.json")
    model_path = os.path.join(pkg_share, "book_recognition", "experiments", "exp_001", "model.pt")

    class_to_idx = load_class_to_idx(json_path)
    weights = MobileNet_V2_Weights.DEFAULT
    mean, std = weights.transforms().mean, weights.transforms().std
    clf_transform = transforms.Compose([
        transforms.Resize((224, 224)),
        transforms.ToTensor(),
        transforms.Normalize(mean=mean, std=std),
    ])

    clf = BookMobileNet(num_classes=len(class_to_idx), pretrained=False).to(device)
    clf = load_model(clf, model_path, device)
    clf.eval()

    # Load image
    frame_bgr = cv2.imread(img_path)
    if frame_bgr is None:
        raise FileNotFoundError(img_path)

    # YOLO detect
    results = yolo.predict(frame_bgr, conf=0.10, verbose=False)[0]

    boxes = []
    for b in results.boxes:
        cls = int(b.cls.item())
        det_conf = float(b.conf.item())
        if cls == book_id:
            x1, y1, x2, y2 = b.xyxy[0].tolist()
            area = (x2 - x1) * (y2 - y1)
            boxes.append((area, det_conf, int(x1), int(y1), int(x2), int(y2)))

    # Fallback si YOLO ne voit rien
    if not boxes:
        img_rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        pil_img = Image.fromarray(img_rgb)

        probs, clf_conf, pred_idx = classify_pil(clf, pil_img, clf_transform, device)
        label = idx_to_label(class_to_idx, pred_idx)

        print("YOLO: aucun livre détecté (fallback full-frame)")
        print(f"CLF : label={label} conf={clf_conf:.2f}")

        topk = torch.topk(probs, k=min(3, probs.numel()))
        print("Top-3:")
        for p, i in zip(topk.values.tolist(), topk.indices.tolist()):
            print(f"  {idx_to_label(class_to_idx, int(i))}: {float(p):.2f}")
        return

    # Sinon on prend la plus grosse bbox book
    boxes.sort(reverse=True, key=lambda t: t[0])
    _, det_conf, x1, y1, x2, y2 = boxes[0]

    crop_bgr = frame_bgr[max(0, y1):max(0, y2), max(0, x1):max(0, x2)]
    if crop_bgr.size == 0:
        print("Crop vide (bbox invalide).")
        return

    crop_rgb = cv2.cvtColor(crop_bgr, cv2.COLOR_BGR2RGB)
    pil_crop = Image.fromarray(crop_rgb)

    probs, clf_conf, pred_idx = classify_pil(clf, pil_crop, clf_transform, device)
    label = idx_to_label(class_to_idx, pred_idx)
    book_name = BOOK_NAMES.get(label, label)

    print("YOLO: aucun livre détecté (fallback full-frame)")
    print(f"CLF : livre={book_name} conf={clf_conf:.2f}")

    BOOK_NAMES = {
    "livre_0": "LOVECRAFT",
    "livre_1": "2",
    "livre_2": "3",
    "livre_3": "4",
    "others": "Livre inconnu"
    }

    topk = torch.topk(probs, k=min(3, probs.numel()))
    print("Top-3:")

    for p, i in zip(topk.values.tolist(), topk.indices.tolist()):
        label = idx_to_label(class_to_idx, pred_idx)
        book_name = BOOK_NAMES.get(label, label)

        print(f"CLF : livre={book_name} conf={clf_conf:.2f}")


if __name__ == "__main__":
    main()