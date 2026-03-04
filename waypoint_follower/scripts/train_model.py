import torch
import torch.nn as nn
import torch.optim as optim
from torch.utils.data import DataLoader, Dataset
import pandas as pd
import cv2
import os
from torchvision import models, transforms

class DriveDataset(Dataset):
    def __init__(self, csv_file, img_dir, transform=None):
        self.data = pd.read_csv(csv_file)
        self.img_dir = img_dir
        self.transform = transform

    def __len__(self):
        return len(self.data)

    def __getitem__(self, idx):
        img_path = os.path.join(self.img_dir, self.data.iloc[idx, 0])
        image = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
        label = torch.tensor(self.data.iloc[idx, 1], dtype=torch.float32)
        if self.transform:
            image = self.transform(image)
        return image, label

# ResNet-18 기반 회귀 모델
model = models.resnet18(pretrained=True)
model.conv1 = nn.Conv2d(1, 64, kernel_size=7, stride=2, padding=3, bias=False) # 흑백 입력용
model.fc = nn.Linear(model.fc.in_features, 1) # 조향각 1개 출력
model = model.to('cuda')

# 학습 로직 (생략된 세부 설정은 데이터 수집 후 진행)
print("RTX 5060 가동 준비 완료. 데이터가 모이면 학습을 시작하세요.")