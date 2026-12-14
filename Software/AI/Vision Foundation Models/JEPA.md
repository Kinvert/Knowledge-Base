# JEPA (Joint Embedding Predictive Architecture)

A JEPA learns by predicting **the representation of a target from the representation of some context**. In an image, the context might show a bicycle frame while the target covers a wheel. The predictor tries to match what another encoder sees at the wheel’s location. It never has to draw the spokes.

Parent: [[Vision Foundation Models]]

---

## 🧠 What is being predicted?

Let $x$ be the visible context, $y$ the observation used to construct the target, and $z$ information about which prediction to make. The general pattern is:

$$
\hat{s}_y = g(f_x(x), z), \qquad s_y = f_y(y).
$$

Training brings the prediction $\hat{s}_y$ close to the target $s_y$ in a learned feature space. The predictor $g$ lets the context and target represent different things: the bicycle frame and wheel need not have identical [[Embeddings]].

- **Joint embedding:** both branches produce features that the prediction task relates.
- **Predictive:** the model must infer something it was not given directly.
- **Architecture:** this describes a relationship between components. It does not prescribe a particular neural network, loss or input modality.

In I-JEPA, position information specifies the target region. In an action-conditioned model, a candidate action can help specify which future to predict.

---

## 🔍 One I-JEPA training example

For a simplified example, a 224 × 224 image split into 16 × 16 patches gives a 14 × 14 grid. Mark a 4 × 5 block over the wheel as one target.

1. **Choose context and targets.** Select a broad context block and remove patches overlapping any target. The real method predicts several large target blocks from one context.
2. **Encode visible patches.** The context [[ViT]] processes the selected patches with their original positions. It does not see the pixels in the hole.
3. **Build the answer key.** A target encoder processes the **full image**. Select the 20 output vectors at the target positions. They already contain information from the rest of the image.
4. **Predict the block.** A smaller predictor receives the context features and position-bearing mask tokens. It returns 20 feature vectors, one per requested position.
5. **Compare corresponding vectors.** The reference implementation normalizes the target features and uses a smooth L1 loss. Gradients update the context encoder and predictor, not the target branch.

The target is a `20 × D` array for feature width `D`, not a single category label or a `64 × 80 × 3` RGB crop. Encoding the crop in isolation would change the answer key.

---

## ⚙️ Why the target encoder moves slowly

If every input mapped to the same vector, the predictor could achieve a small error without learning anything useful. This failure is called **representation collapse**.

I-JEPA stops gradients through the targets and updates the target encoder after the optimizer step using an exponential moving average of context encoder weights:

$$
\theta_{\text{target}} \leftarrow m\,\theta_{\text{target}} + (1-m)\,\theta_{\text{context}}.
$$

For $m=0.99$, a weight moving from a target value of 2 toward a context value of 3 becomes 2.01. The target can improve without immediately chasing the predictor’s error. This asymmetry helps stabilize training; low loss alone still does not establish useful features.

Mask geometry matters too. Tiny holes may be predictable from adjacent texture. With almost no informative context, many different targets fit equally well. I-JEPA favors large targets and context spread across the image.

---

## ⚖️ Compare the learning signals

| Method | Available information | Training target |
|---|---|---|
| [[Plain ViT]] | Labeled image | Class label, possibly mixed by augmentation |
| Masked autoencoder (MAE) | Visible patches | Missing pixel values in the original MAE |
| I-JEPA | Visible image context and target positions | Contextualized features of hidden patches |
| V-JEPA | Visible parts of a video | Hidden space-time features |
| [[SigLIP]] | Images and candidate captions | Whether each pair matches |
| [[SigLIP 2]] | Paired data plus additional image views | Image–text matching, language and teacher-feature targets |

I-JEPA does not need a batch of unrelated images as negatives. It also has no text encoder trained to interpret a query such as “find the bicycle.”

---

## 🎞️ From video features to planning

**V-JEPA** extends feature prediction to video. A masked interval can have visible frames on both sides. Inferring the missing motion in that setting is different from forecasting using only the past.

**V-JEPA 2** first learns from video and images without action labels. **V-JEPA 2-AC** adds action-conditioned prediction through post-training on robot trajectories. Given a current observation, different action sequences can then lead to different predicted features.

For example, a planner can compare predicted outcomes with features of a goal photograph. The prediction model estimates outcomes; the planner chooses an action sequence. An image-only I-JEPA encoder does not supply that transition model.

---

## 🧪 How to test the representation

- Freeze the encoder and train a linear head for [[Image Classification]]. This tests how accessible class information is without changing the encoder.
- Keep the patch grid and fit a head for [[Depth Estimation]]. A good image-level classifier can still discard spatial detail.
- For video, compare performance on normal and shuffled frame order. If the score barely changes, the task may reward appearance more than motion.

---

## 📚 Primary sources

- [Assran et al. — I-JEPA](https://arxiv.org/abs/2301.08243) · [Reference training loop](https://github.com/facebookresearch/ijepa/blob/main/src/train.py)
- [Bardes et al. — Revisiting Feature Prediction for Learning Visual Representations from Video](https://arxiv.org/abs/2404.08471)
- [Assran et al. — V-JEPA 2: Understanding, Prediction and Planning](https://arxiv.org/abs/2506.09985)
- [He et al. — Masked Autoencoders Are Scalable Vision Learners](https://arxiv.org/abs/2111.06377)
