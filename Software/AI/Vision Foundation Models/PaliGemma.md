# PaliGemma

PaliGemma is a vision-language model from Google that takes an image and a task prompt, then generates a sequence of tokens. Asked “What number is printed on the blue bin?” it can produce an answer such as `17` without being given a list of possible numbers.

Parent: [[Vision Foundation Models]]

---

## 🧩 How an image reaches Gemma

The original PaliGemma combines three components:

| Component | Role |
|---|---|
| [[SigLIP]] So400m/14 image encoder | Produces a sequence of spatial features, one per image patch |
| Linear projection | Converts each feature to the width of a Gemma token embedding |
| Gemma 2B language model | Reads the projected features and prompt, then generates the answer |

SigLIP normally compares a pooled image embedding with a separately encoded caption. PaliGemma keeps the **unpooled image features** and uses Gemma to process the text. It does not retrieve a caption with SigLIP’s text encoder.

The projection changes the width of each vector but preserves the number and order of image positions. The visual vectors enter the language model directly; they do not have to be converted into words first.

---

## 🔎 Trace one question

Suppose a photograph shows two bins, one blue marked `17` and one red marked `23`. Use a checkpoint trained for visual question answering.

1. Resize the photograph to the checkpoint’s input size. At 224 × 224, the [[ViT]] produces a 16 × 16 grid of 14-pixel patches.
2. Project the 256 patch features into Gemma’s embedding space.
3. Append the beginning-of-sequence token, the prompt `answer en What number is on the blue bin?` and a newline separator.
4. In the language model, image and prompt positions form a **bidirectional prefix**. The image positions can attend to “blue” as well as the rest of the prompt.
5. Generate the answer **autoregressively**. Each output position can see the prefix and earlier answer tokens, never future answer tokens.

The prefix is the input. The suffix is the answer the model learns to predict. During fine-tuning, applying the language loss to the answer positions avoids training the model to reproduce the user’s question.

A useful test is to ask again about the *red* bin without changing the photograph. A model that returns `17` both times may be reading visible text but failing to associate it with the requested object.

---

## 📝 What a task prompt requests

These are task prefixes, not a universal chat template. Checkpoint support varies. Supply the image first and let the matching processor handle image slots and separators. In the examples `\n` denotes a newline.

| Example prompt | Expected output form | How to evaluate it |
|---|---|---|
| `caption en\n` | Short English caption | Check object and attribute accuracy |
| `answer en What color is the bin?\n` | Short answer | Compare with accepted answers |
| `ocr` | Transcribed text on supported pretrained models | Character error rate |
| `detect bin ; washer\n` | Location tokens and labels | Box overlap and missed objects |
| `segment the blue bin\n` | Location and mask tokens | Decode the mask and measure overlap |

**Pretrained (PT)** checkpoints are intended for adaptation. **Mix** checkpoints have additional training on a mixture of tasks and are convenient for trying supported prompts. **Fine-tuned (FT)** checkpoints specialize in a particular task and may only accept its format.

---

## 📦 Decoding a detection

An illustrative response to `detect bin` is:

```text
<loc0256><loc0128><loc0768><loc0640> bin
```

The four values are ordered **top, left, bottom, right**: $(y_{min},x_{min},y_{max},x_{max})$. They are quantized coordinates, not pixel indices. For the standard direct resize, divide by 1,024 and scale each axis back to its original size.

For an 800-pixel-wide, 600-pixel-high photograph:

| Coordinate | Calculation | Pixel |
|---|---|---:|
| Top | 256 / 1,024 × 600 | 150 |
| Left | 128 / 1,024 × 800 | 100 |
| Bottom | 768 / 1,024 × 600 | 450 |
| Right | 640 / 1,024 × 800 | 500 |

A drawing library expecting `(x, y)` corners needs **(100, 150)** and **(500, 450)**. If the pipeline cropped or letterboxed the image, undo that transform as well. For segmentation, the box only locates the instance; a separate decoder reconstructs its mask from the segmentation tokens.

---

## 📐 Resolution and generation cost

| Checkpoint input | Image grid | Visual prefix positions |
|---|---|---:|
| 224 × 224 | 16 × 16 | 256 |
| 448 × 448 | 32 × 32 | 1,024 |
| 896 × 896 | 64 × 64 | 4,096 |

A higher resolution may preserve small print. It also gives the language model a longer prefix to process and more positions to attend to while decoding. A two-character answer can still have a substantial input cost.

When one small label matters and its location is known, compare a crop against a larger full-frame checkpoint. The crop gives the label more pixels but may remove the color or neighbor needed to identify it.

---

## 🔄 PaliGemma versus PaliGemma 2

The first model starts from SigLIP and the original **Gemma 2B**. Multimodal pretraining updates the image encoder, projection and language model together. Higher-resolution training and task-specific transfer follow.

**PaliGemma 2** pairs the same SigLIP So400m vision backbone family with **Gemma 2** language models of 2B, 9B or 27B parameters. The “2” in the model name does not mean it uses [[SigLIP 2]].

For catalog retrieval, use a dual encoder so image vectors can be cached and searched. Use PaliGemma when the required output is a new string, a box or a mask conditioned on a prompt. Validate generated identifiers against the source image before treating them as records.

---

## 🔗 Related concepts

- [[LLM]] — next-token generation after the visual and textual prefix.
- [[Tokenization]] — how text and special location symbols become token IDs.
- [[Semantic Segmentation]] — per-pixel class prediction, distinct from selecting one instance by a referring expression.
- [[OpenVLA]] — a different use of vision-conditioned token prediction, for actions rather than captions.

---

## 📚 Sources

- [Beyer et al. — PaliGemma: A versatile 3B VLM for transfer](https://arxiv.org/abs/2407.07726)
- [Steiner et al. — PaliGemma 2](https://arxiv.org/abs/2412.03555)
- [Google — PaliGemma task prompts and checkpoint support](https://gemma.ai/models/paligemma/prompting/)
- [Hugging Face — PaliGemma detection and segmentation examples](https://huggingface.co/blog/paligemma)
