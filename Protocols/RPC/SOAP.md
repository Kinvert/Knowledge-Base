# SOAP (Simple Object Access Protocol)

SOAP defines how to package a structured message in [[XML]], which parts a recipient must process, and how to report a fault. A common use is a remote procedure call: the client sends an operation and its arguments, then receives a result. SOAP also supports document exchange without a method call.

Parents: [[RPC Protocols]] · [[Cloud and Web Protocols]]

---

## 📦 Read a message from the outside in

In [[RealFlight FlightAxis Link]], a client submits a vector of simulated controls and receives aircraft state. Four different sets of rules apply to the same bytes:

| Layer | What it defines | Example |
|---|---|---|
| [[TCP]] | Ordered byte stream | A reply may span multiple reads |
| [[HTTP]] | Request target, headers, response status and body framing | `POST /`, `Content-Type`, `Content-Length` |
| SOAP | Envelope, processing rules and faults | `Envelope`, `Header`, `Body`, `Fault` |
| Application contract | Operation, arguments, result and units | `ExchangeData`, channel order, physics time in seconds |

XML supplies the syntax for both the SOAP envelope and the application data. It does not decide whether a number is a bitmask, an angle or a timestamp.

---

## 🔍 A complete SOAP 1.1 envelope

This is an illustrative **clock service**, not a RealFlight operation. Its application namespace is `urn:example:clock`.

```xml
<?xml version="1.0" encoding="UTF-8"?>
<s:Envelope xmlns:s="http://schemas.xmlsoap.org/soap/envelope/"
            xmlns:c="urn:example:clock">
  <s:Header>
    <c:TraceId>run-42</c:TraceId>
  </s:Header>
  <s:Body>
    <c:ReadClock>
      <c:ClockName>physics</c:ClockName>
    </c:ReadClock>
  </s:Body>
</s:Envelope>
```

- **Envelope** is the document root. Its namespace identifies the SOAP version. The literal prefix `s` is arbitrary.
- **Header** is optional and comes before the body. Each header block has its own meaning and intended recipient. The example trace ID is application metadata, not a built-in SOAP field.
- **Body** is required. Here it contains a request to read one clock. A response could contain `ReadClockResponse` with a value and unit, if that is what the service defines.
- **`mustUnderstand`** on a header block changes processing. A node targeted by a mandatory block must understand and process it or generate a fault. It cannot simply ignore the block.

The SOAP header is **inside the XML document**. The HTTP headers are outside it. A SOAP 1.1 request for this example might have `Content-Type: text/xml; charset=utf-8` and `SOAPAction: "urn:example:clock:ReadClock"`. The action identifier is not necessarily the endpoint URL.

---

## ⚖️ SOAP 1.1 versus 1.2

| Detail | SOAP 1.1 | SOAP 1.2 |
|---|---|---|
| Envelope namespace | `http://schemas.xmlsoap.org/soap/envelope/` | `http://www.w3.org/2003/05/soap-envelope` |
| Common HTTP media type | `text/xml` | `application/soap+xml` |
| HTTP action indicator | `SOAPAction` request header | Optional `action` media-type parameter |
| Header recipient | `actor` | `role` |
| Fault category examples | `Client`, `Server` | `Sender`, `Receiver` |
| Fault explanation | `faultstring` | `Reason` with one or more `Text` elements |
| Specification status | W3C Note | W3C Recommendation |

Changing only the HTTP header does not convert a 1.1 message into 1.2. Compare the envelope URI, the HTTP binding and the fault structure. SOAP 1.2 uses “SOAP” as the protocol name rather than expanding the historical acronym.

---

## 🧾 What WSDL and XSD contribute

A service can publish **WSDL** (Web Services Description Language) so a client generator knows what messages, bindings and endpoints exist. **XSD** (XML Schema Definition) describes the structure and types of XML content. Neither is the SOAP message itself.

For a WSDL 1.1 service, work backward from one call:

1. The **service and port** identify an endpoint and a binding.
2. The **binding** specifies the wire details, such as SOAP over HTTP and the operation’s action.
3. The **port type** names operations and their input and output messages.
4. **Messages and types** describe the data, often by referring to XML Schema elements.

A document/literal service puts schema-defined document content in the body. An RPC-style service organizes a call around an operation and its parameters. **Style** (document or RPC) and **use** (literal or encoded) are separate choices.

SOAP does not require a published WSDL. When working from a reference client, preserve exact operation names, namespaces and ordering, and label the behavior by version. A generated stub still cannot infer which aircraft input represents throttle or whether repeating an operation is safe.

---

## ⚠️ A fault is a message, not just an HTTP status

A SOAP 1.1 service could reject an unknown clock with this body inside an HTTP 500 response:

```xml
<s:Envelope xmlns:s="http://schemas.xmlsoap.org/soap/envelope/"
            xmlns:c="urn:example:clock">
  <s:Body>
    <s:Fault>
      <faultcode>s:Client</faultcode>
      <faultstring>Unknown clock</faultstring>
      <detail><c:ClockName>render</c:ClockName></detail>
    </s:Fault>
  </s:Body>
</s:Envelope>
```

The fault code is a qualified name, the string is for people, and `detail` carries application-specific information. A proxy’s HTML error page with the same HTTP status is **not** a SOAP fault.

| Observation | What is known | Sensible response |
|---|---|---|
| Connection refused | No connection to this endpoint | Check the service and address |
| Read timed out after sending | Execution outcome is unknown | Reconcile state before retrying a mutation |
| HTTP 415 | The endpoint rejected the media type | Check SOAP version and binding |
| SOAP `Client` or `Sender` fault | A problem with the submitted message was reported | Correct the request before resending |
| SOAP `Server` or `Receiver` fault | Processing failed at the receiver | Inspect details; retry only if safe |
| Normal response with stale physics time | The call returned, but the simulated state did not advance | Check the application clock |

A robust client retains the HTTP status and bounded response body, checks for a SOAP fault if the payload is SOAP, then validates the expected application result. Do not discard the response body solely because the status is non-2xx.

---

## 🔐 What SOAP does not provide by itself

- **Confidentiality and authentication:** ordinary SOAP over plain HTTP exposes the XML. [[HTTPS]] protects a transport connection. WS-Security can add message signatures, encryption and security tokens where both parties support and configure it.
- **Exactly-once execution:** SOAP alone cannot tell a client whether a timed-out reset already happened. Duplicate suppression needs an application or messaging contract.
- **Safe parsing:** bound body size, use a parser appropriate for untrusted XML, and disable unnecessary external resource resolution. Do not log complete envelopes containing credentials or private payloads.
- **Real-time guarantees:** the protocol defines messages, not a deadline. Measure serialization, queueing, transport and server work on the actual path.

---

## 🔄 Comparing interfaces

| Interface | Unit of interaction | How the contract is expressed |
|---|---|---|
| SOAP | XML envelope with a body and optional headers | SOAP binding, often WSDL and XSD |
| XML-RPC | Method name and typed arguments | Fixed XML-RPC vocabulary and service documentation |
| JSON-RPC | Method, parameters and request ID | JSON-RPC envelope plus method definitions |
| HTTP resource API | Operation on an identified resource | HTTP semantics, optionally OpenAPI |
| [[gRPC]] | Typed method or stream | Usually a `.proto` service and [[Protobuf]] messages |
| [[MAVLink]] | Identified telemetry or command message | Message dialect and field definitions |

Using XML in a POST does not make a service SOAP. Conversely, the presence of an operation inside a SOAP body does not make it XML-RPC.

---

## 📚 Specifications and examples

- [SOAP 1.1 — envelope, fault, HTTP binding and RPC](https://www.w3.org/TR/2000/NOTE-SOAP-20000508/)
- [SOAP 1.2 Part 1 — Messaging Framework](https://www.w3.org/TR/soap12-part1/) · [Part 2 — Adjuncts and HTTP binding](https://www.w3.org/TR/soap12-part2/)
- [WSDL 1.1](https://www.w3.org/TR/wsdl) · [XML Schema primer](https://www.w3.org/TR/xmlschema-0/)
- [OASIS — Web Services Security: SOAP Message Security 1.1.1](https://docs.oasis-open.org/wss-m/wss/v1.1.1/os/wss-SOAPMessageSecurity-v1.1.1-os.html)
- [[RealFlight FlightAxis Link]] — a concrete SOAP 1.1 exchange where the returned timestamp matters as much as the HTTP status.
