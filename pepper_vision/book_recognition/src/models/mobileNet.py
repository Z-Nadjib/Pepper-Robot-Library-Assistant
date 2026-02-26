import torch.nn as nn
from torchvision.models import mobilenet_v2, MobileNet_V2_Weights


class BookMobileNet(nn.Module):
    """
    MobileNetV2 pré-entraîné.
    Input  : (B, 3, 224, 224)
    Output : (B, num_classes)
    """
    def __init__(self, num_classes: int, pretrained: bool = True, freeze_backbone: bool = False):
        super().__init__()

        weights = MobileNet_V2_Weights.DEFAULT if pretrained else None
        self.model = mobilenet_v2(weights=weights)

        # Remplace la couche finale
        in_features = self.model.classifier[1].in_features
        self.model.classifier[1] = nn.Linear(in_features, num_classes)

        # Vu qu'on n'a pas bcp d'images
        if freeze_backbone:
            for p in self.model.features.parameters():
                p.requires_grad = False

    def forward(self, x):
        return self.model(x)