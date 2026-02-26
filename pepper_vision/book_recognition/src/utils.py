import os
import torch
import json


def save_model(model, path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    torch.save(model.state_dict(), path)


def load_model(model, path, device):
    model.load_state_dict(torch.load(path, map_location=device))
    model.to(device)
    model.eval()
    return model


def idx_to_label(class_to_idx, idx):
    idx_to_class = {v: k for k, v in class_to_idx.items()}
    return idx_to_class[idx]


def load_books_db(path="database/books.json"):
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def get_book_info(label, db):
    return db.get(label, None)


def save_class_to_idx(class_to_idx, path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        json.dump(class_to_idx, f, ensure_ascii=False, indent=2)


def load_class_to_idx(path):
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)

