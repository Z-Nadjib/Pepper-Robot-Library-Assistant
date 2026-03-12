import random
import torch
import torch.nn as nn
from torch.utils.data import DataLoader, Subset
from torchvision import transforms
from torchvision.models import MobileNet_V2_Weights

from src.data.dataset import BookDataset
from src.models.mobileNet import BookMobileNet
from src.utils import save_model, save_class_to_idx


def stratified_split_indices(samples, train_ratio=0.8, val_ratio=0.1, test_ratio=0.1, seed=42):
    assert abs(train_ratio + val_ratio + test_ratio - 1.0) < 1e-6
    rnd = random.Random(seed)

    by_class = {}
    for i, (_, y) in enumerate(samples):
        by_class.setdefault(y, []).append(i)

    train_idx, val_idx, test_idx = [], [], []

    for y, idxs in by_class.items():
        rnd.shuffle(idxs)
        n = len(idxs)
        if n < 3:
            # trop peu: on met 1 en train, le reste en val/test si possible
            if n >= 1: train_idx.append(idxs[0])
            if n >= 2: val_idx.append(idxs[1])
            if n >= 3: test_idx.append(idxs[2])
            continue

        n_train = max(1, int(n * train_ratio))
        n_val   = max(1, int(n * val_ratio))
        # le reste en test
        n_test  = n - n_train - n_val
        if n_test < 1:
            # force au moins 1 en test
            n_test = 1
            if n_train > 1:
                n_train -= 1
            else:
                n_val -= 1

        train_idx.extend(idxs[:n_train])
        val_idx.extend(idxs[n_train:n_train + n_val])
        test_idx.extend(idxs[n_train + n_val:n_train + n_val + n_test])

    rnd.shuffle(train_idx)
    rnd.shuffle(val_idx)
    rnd.shuffle(test_idx)
    return train_idx, val_idx, test_idx


@torch.no_grad()
def evaluate(model, loader, device):
    model.eval()
    correct, total = 0, 0
    for x, y in loader:
        x, y = x.to(device), y.to(device)
        out = model(x)
        preds = out.argmax(dim=1)
        correct += (preds == y).sum().item()
        total += y.size(0)
    return correct / max(1, total)


def train():
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")

    # ---- transforms (MobileNet)
    weights = MobileNet_V2_Weights.DEFAULT
    mean, std = weights.transforms().mean, weights.transforms().std

    transform_train = transforms.Compose([
        transforms.Resize((256, 256)),
        transforms.RandomResizedCrop(224, scale=(0.8, 1.0)),
        transforms.RandomRotation(15),
        transforms.ColorJitter(brightness=0.25, contrast=0.25, saturation=0.15),
        transforms.ToTensor(),
        transforms.Normalize(mean=mean, std=std),
    ])

    transform_eval = transforms.Compose([
        transforms.Resize((224, 224)),
        transforms.ToTensor(),
        transforms.Normalize(mean=mean, std=std),
    ])

    # ---- base dataset pour récupérer samples
    base = BookDataset("dataset/train", transform=None)
    train_idx, val_idx, test_idx = stratified_split_indices(
        base.samples, train_ratio=0.8, val_ratio=0.1, test_ratio=0.1, seed=42
    )

    # ---- datasets avec transforms différents
    ds_train = BookDataset("dataset/train", transform=transform_train)
    ds_val   = BookDataset("dataset/train", transform=transform_eval)
    ds_test  = BookDataset("dataset/train", transform=transform_eval)

    train_loader = DataLoader(Subset(ds_train, train_idx), batch_size=16, shuffle=True)
    val_loader   = DataLoader(Subset(ds_val, val_idx), batch_size=32, shuffle=False)
    test_loader  = DataLoader(Subset(ds_test, test_idx), batch_size=32, shuffle=False)

    print(f"Split sizes: train={len(train_idx)} val={len(val_idx)} test={len(test_idx)}")

    # ---- model
    model = BookMobileNet(num_classes=len(ds_train.class_to_idx),
                          pretrained=True,
                          freeze_backbone=False).to(device)

    criterion = nn.CrossEntropyLoss()
    optimizer = torch.optim.AdamW(model.parameters(), lr=3e-4, weight_decay=1e-4)

    best_val = 0.0
    for epoch in range(30):
        model.train()
        total_loss = 0.0

        for x, y in train_loader:
            x, y = x.to(device), y.to(device)
            out = model(x)
            loss = criterion(out, y)

            optimizer.zero_grad()
            loss.backward()
            optimizer.step()

            total_loss += loss.item()

        val_acc = evaluate(model, val_loader, device)
        print(f"Epoch {epoch:02d} | loss={total_loss/len(train_loader):.4f} | val_acc={val_acc:.3f}")

        if val_acc > best_val:
            best_val = val_acc
            save_model(model, "experiments/exp_001/model.pt")
            save_class_to_idx(ds_train.class_to_idx, "experiments/exp_001/class_to_idx.json")

    # ---- final eval
    val_acc = evaluate(model, val_loader, device)
    test_acc = evaluate(model, test_loader, device)

    print(f"\nFINAL: val_acc={val_acc*100:.1f}% | test_acc={test_acc*100:.1f}%")
    print(f"Best val during training = {best_val*100:.1f}% (model saved)")

if __name__ == "__main__":
    train()