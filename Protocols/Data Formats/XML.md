# XML (Extensible Markup Language)

XML is a text format for representing documents and structured data as a tree of named elements. It defines how to write the tree, not what the names mean. A simulator can use XML for aircraft state, a robot description for joint geometry, and a map for geographic features.

Parent: [[Serialization Protocols]]

---

## 🌳 Reading one tree

This illustrative record describes two samples from a simulation. It is a small XML vocabulary for the example, not the RealFlight wire format.

```xml
<?xml version="1.0" encoding="UTF-8"?>
<run xmlns="urn:example:sim" id="R7">
  <label>Roll &amp; pitch</label>
  <sample t="0.000"><rate unit="deg/s">0</rate></sample>
  <sample t="0.005"><rate unit="deg/s">90</rate></sample>
  <comment/>
</run>
```

| Part | Example | How to interpret it |
|---|---|---|
| XML declaration | `encoding="UTF-8"` | Declares how bytes represent characters |
| Root element | `run` | The single outer element of a document |
| Attribute | `id="R7"` | A value attached to an element; attribute order is not meaningful |
| Child element | `sample` | A node in an ordered sequence; the same name can repeat |
| Text content | `90` | Characters until an application or schema assigns a numeric type |
| Entity reference | `&amp;` | Represents one literal ampersand in the parsed text |
| Empty element | `<comment/>` | A present element with no content, equivalent to `<comment></comment>` |

Repeated children are important. Converting these samples directly to a dictionary keyed only by `sample` would discard a measurement. In a channel vector, doing the same to repeated `item` elements can erase all but one channel.

---

## 🏷️ Namespaces: identify a name by URI and local part

The root’s `xmlns="urn:example:sim"` sets a default namespace for unprefixed **elements** in scope. In the example, `sample` means `{urn:example:sim}sample`. The unprefixed attribute `t` remains simply `t`.

The following uses a different spelling for the same element name:

```xml
<sim:sample xmlns:sim="urn:example:sim" t="0.005">
  <sim:rate unit="deg/s">90</sim:rate>
</sim:sample>
```

- A prefix such as `sim` is a local abbreviation. Renaming the prefix while keeping the URI does not change the expanded element name.
- A namespace URI is an identifier. Parsing the document does not require downloading anything from that address.
- The same local name in two different namespaces can mean two different things. Removing every prefix before parsing loses that distinction.
- An **unprefixed** element is not automatically in its parent’s **prefixed** namespace. In `<s:Body><ReturnData/></s:Body>`, the child has no namespace unless a default namespace is in scope.

This last case explains a common [[SOAP]] bug: a query can find the envelope and body but miss the application data by incorrectly applying the SOAP namespace to all descendants.

---

## 🧪 Parse all samples in Python

Save the first document as `run.xml`. This [[Python]] example reads a trusted file, checks one expected unit, and preserves the order of repeated children.

```python
from math import isfinite, radians
from xml.etree import ElementTree as ET

def read_rates(root):
    ns = {"s": "urn:example:sim"}
    if root.tag != "{urn:example:sim}run":
        raise ValueError("unexpected root or namespace")
    points = []
    for sample in root.findall("s:sample", ns):
        rate = sample.find("s:rate", ns)
        if rate is None or rate.get("unit") != "deg/s" or not rate.text:
            raise ValueError("expected a rate in deg/s")
        t = float(sample.attrib["t"])
        omega = radians(float(rate.text))
        if not isfinite(t) or not isfinite(omega):
            raise ValueError("non-finite measurement")
        if points and t <= points[-1][0]:
            raise ValueError("expected strictly increasing sample times")
        points.append((t, omega))
    return points

print(read_rates(ET.parse("run.xml").getroot()))
```

Expected output: `[(0.0, 0.0), (0.005, 1.5707963267948966)]`. The `s` in the Python mapping need not appear in the file. The query works because the URI matches.

For this particular record, duplicate times are invalid. A live simulator can legitimately repeat a timestamp while paused. Decide whether to reject, skip or retain such samples at the application boundary, not in the XML grammar.

---

## ✅ Well-formed, schema-valid and meaningful are different tests

| Check | Example failure | Who detects it? |
|---|---|---|
| Well-formed XML | Closing `rate` with `</Rate>` | XML parser |
| Namespace correctness | Using an undeclared prefix | Namespace-aware parser |
| Schema validity | A required attribute is absent, or a value violates an XSD type | Validator configured with the applicable schema |
| Application contract | Twelve channels expected, eight supplied | Schema if constrained, otherwise the application |
| Physical meaning | Value in degrees interpreted as radians | Unit and domain checks |
| Temporal consistency | Simulator time rewound within a recorded run | Stateful reader or analysis code |

An **XSD** (XML Schema Definition) can constrain child order, occurrence counts, data types and ranges. An ordinary XML parse does not automatically perform XSD validation. A namespace declaration is not a validation request.

### Missing, empty and zero

- No `rate` child means the field is absent.
- `<rate/>` means the field is present without text.
- `<rate>0</rate>` contains an explicit value. Zero can be a valid sensor reading.
- `xsi:nil="true"` can represent a nil value under an XML Schema contract that permits it. Empty and nil are not synonyms.

Using `value or 0` to replace every missing reading can make a broken telemetry feed look like a stationary vehicle.

---

## 🔧 Writing and transporting XML

Use a serializer for text containing punctuation. It escapes markup characters and emits the bytes that the transport must carry.

```python
from xml.etree import ElementTree as ET

label = ET.Element("label")
label.text = "A & B < 5 µs"
body = ET.tostring(label, encoding="utf-8")
print(body.decode("utf-8"))
print(len(body))
```

The serialized text contains `&amp;` and `&lt;`. The `µ` character takes two UTF-8 bytes. For an uncompressed [[HTTP]] body, `Content-Length` counts the serialized bytes, not the number of characters in the original label.

For a small configuration file, building a tree is convenient. For a long log, an event-based parser can process complete records as they arrive and release processed nodes. A [[TCP]] read boundary is not an XML document boundary; use the transport’s message framing first.

For untrusted input, restrict document size and parser resource use. Avoid loading external DTDs or entities and do not fetch arbitrary schemas supplied by a document. Check the parser’s security guidance rather than assuming all XML libraries behave alike.

---

## ⚖️ Choosing a representation

| Format | Natural shape | Where it fits |
|---|---|---|
| XML | Ordered elements, attributes and mixed text | Documents, schemas, robot descriptions and SOAP |
| [[JSON]] | Objects, arrays and scalar values | Web APIs and simple state records |
| CSV | Rows with a shared set of columns | Flat measurements in a spreadsheet |
| [[Protobuf]] | Typed fields with numerical identifiers | Compact messages shared across languages |
| [[HDF5]] | Named groups and multidimensional datasets | Large numerical arrays and experiments |
| [[Parquet]] | Typed columns grouped for analytical reads | Scanning selected columns across many records |

One application can use several of these: receive XML over a simulator interface, validate and convert its fields, then store many runs as typed columns for analysis.

---

## 🔗 XML vocabularies in the vault

- [[RealFlight FlightAxis Link]] — repeated channel elements and simulator state inside a SOAP envelope.
- [[URDF]] — robot links, joints and their geometry.
- [[XACRO]] — macros that generate robot description XML.
- [[KML]] — geographic features and placemarks.

---

## 📚 References

- [W3C — XML 1.0](https://www.w3.org/TR/xml/) · [Namespaces in XML](https://www.w3.org/TR/xml-names/) · [XML Schema primer](https://www.w3.org/TR/xmlschema-0/)
- [Python — ElementTree](https://docs.python.org/3/library/xml.etree.elementtree.html) · [XML security](https://docs.python.org/3/library/xml.html#xml-security)
