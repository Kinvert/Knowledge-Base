# Plain ViT — Lucas Beyer’s ImageNet Baseline

Can a Vision Transformer trained from scratch on ImageNet-1k perform well without a teacher or a larger pretraining dataset? In 2022, **Lucas Beyer, Xiaohua Zhai and Alexander Kolesnikov** reported **80.0% top-1 accuracy** after 300 epochs with a small ViT and a short list of changes.

Parent: [[Vision Foundation Models]]

---

## 🧭 Which ViT paper?

Lucas Beyer co-authored both studies. The name *plain ViT* describes the deliberately simple baseline in the second one, not a separate architecture invented by Beyer alone.

| Paper | Main question | Experiment to remember |
|---|---|---|
| *An Image is Worth 16x16 Words* (2020 preprint, ICLR 2021) | Can a [[ViT]] transfer well after large-scale training? | Pretrain on large image datasets and adapt to smaller benchmarks |
| *Better plain ViT baselines for ImageNet-1k* (2022) | How much does the training recipe matter at smaller data scale? | Train ViT-S/16 on ImageNet-1k and change individual settings |

The first study’s ImageNet-only result was part of a data-scale comparison. Treating it as the best achievable result on ImageNet alone would confuse a particular training setup with an architectural limit.

---

## ⚙️ What changed?

The authors used **ViT-S/16** with 224 × 224 crops: 196 patch tokens per image. The encoder still consists of ordinary attention and feed-forward blocks.

| Choice | Earlier setting in the comparison | Improved baseline |
|---|---|---|
| Image readout | Learned class token | Global average pooling over patch outputs |
| Position information | Learned embeddings | Fixed 2D sine and cosine features |
| Batch size | 4,096 | 1,024 |
| Image augmentation | Crop and flip | Also RandAugment |
| Training examples | Individual images and labels | Also Mixup of images and targets |
| Head in the main run | MLP with a hidden `tanh` layer | Same; a linear head is tested separately |

**Global average pooling** happens after the encoder. The model first exchanges information across the grid, then averages the 196 contextualized vectors. Averaging the raw patches before attention would destroy the spatial arrangement.

**Fixed 2D positions** encode row and column using sine and cosine functions at several frequencies. Unlike a learned lookup table, the position function itself has no parameters to fit.

**Mixup** changes the target as well as the pixels. A training example made of 75% bicycle image and 25% car image gets a target with weights 0.75 and 0.25 for those classes. The weights describe the blend, not estimates of object area.

---

## 📊 Reading the ablations

The following are ImageNet-1k top-1 percentages from Table 1 of the [2022 paper](https://arxiv.org/html/2205.01580v1#S3). Rows starting with “Restore” change one choice relative to the improved setup. The bottom two rows start from the original setup instead.

| ViT-S/16 training setup | 90 epochs | 150 epochs | 300 epochs |
|---|---:|---:|---:|
| Improved baseline | 76.5 | 78.5 | 80.0 |
| Remove RandAugment and Mixup | 73.6 | 73.7 | 73.7 |
| Restore learned positions | 75.0 | 78.0 | 79.6 |
| Restore batch size 4,096 | 74.7 | 77.3 | 78.6 |
| Restore class token | 75.0 | 76.9 | 78.2 |
| Replace MLP head with linear head | 76.7 | 78.6 | 79.8 |
| Original plus RandAugment and Mixup | 71.6 | 74.8 | 76.1 |
| Original setup | 66.8 | 67.2 | 67.1 |

Three comparisons are especially useful:

- **Training longer depends on augmentation.** From 90 to 300 epochs, the improved setup gains 3.5 percentage points. Without RandAugment and Mixup it gains only 0.1.
- **Effects depend on the starting point.** At 300 epochs, adding the augmentations to the original setup gains 9.0 points. Removing them from the improved setup costs 6.3. The row differences are not independent contributions to add together.
- **A more complicated head did little here.** The 300-epoch gap between the two heads was 0.2 points. That comparison says nothing about the need for the MLPs *inside* each encoder block.

---

## 🧪 How to compare another training recipe

1. Keep the model size, patch size and crop resolution fixed. A smaller patch changes both spatial detail and computation.
2. Tune on a held-out split. The authors reserved 1% of ImageNet’s training data as a small validation set rather than repeatedly selecting on the official validation set.
3. Report both examples seen and optimizer updates. At the same epoch count, a batch of 1,024 gives roughly four times as many updates as a batch of 4,096.
4. State whether the run used a teacher, external data or higher-resolution fine-tuning. The improved baseline used none of these, and omitted dropout and stochastic depth.

This is a supervised [[Image Classification]] baseline. Its result does not measure how well features support text search, localization or video understanding.

---

## 🔗 Related research

- [[JEPA]] — changes the target from a class label to a predicted representation.
- [[SigLIP]] — another Beyer collaboration, learning image–text correspondence instead of fixed ImageNet classes.
- [[PaliGemma]] — reuses a pretrained vision encoder for generative tasks.

---

## 📚 Primary sources

- [Beyer, Zhai and Kolesnikov — Better plain ViT baselines for ImageNet-1k](https://arxiv.org/abs/2205.01580) — Table 1 and Appendix A contain the ablations and configuration.
- [Dosovitskiy et al. — An Image is Worth 16x16 Words](https://arxiv.org/abs/2010.11929) — original ViT study.
- [Google Research — big_vision](https://github.com/google-research/big_vision) — research codebase used for these experiments.
