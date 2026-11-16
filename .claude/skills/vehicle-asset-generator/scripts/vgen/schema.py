"""JSON Schema validation without dependencies.

Uses the `jsonschema` package when it is installed; otherwise a built-in
validator that covers the subset of draft 2020-12 the vehicle spec schema
uses: type, enum, const, properties, required, additionalProperties,
items, minItems, maxItems, minimum, maximum, exclusiveMinimum,
exclusiveMaximum, pattern, oneOf, anyOf, allOf and local $ref.
"""

import json
import re

_TYPES = {
    "object": lambda v: isinstance(v, dict),
    "array": lambda v: isinstance(v, list),
    "string": lambda v: isinstance(v, str),
    "integer": lambda v: isinstance(v, int) and not isinstance(v, bool),
    "number": lambda v: isinstance(v, (int, float)) and not isinstance(v, bool),
    "boolean": lambda v: isinstance(v, bool),
    "null": lambda v: v is None,
}


def _path(p):
    return "/" + "/".join(str(x) for x in p) if p else "/"


class _Validator:
    def __init__(self, root):
        self.root = root

    def resolve(self, ref):
        if not ref.startswith("#/"):
            raise ValueError(f"only local $ref supported: {ref}")
        node = self.root
        for part in ref[2:].split("/"):
            node = node[part]
        return node

    def errors(self, value, schema, path):
        out = []
        if schema is True or schema == {}:
            return out
        if "$ref" in schema:
            out += self.errors(value, self.resolve(schema["$ref"]), path)
        t = schema.get("type")
        if t is not None:
            types = t if isinstance(t, list) else [t]
            if not any(_TYPES[x](value) for x in types):
                return out + [(path, f"expected {' or '.join(types)}, got {type(value).__name__}")]
        if "const" in schema and value != schema["const"]:
            out.append((path, f"must be {schema['const']!r}"))
        if "enum" in schema and value not in schema["enum"]:
            out.append((path, f"must be one of {schema['enum']}"))
        if _TYPES["number"](value):
            if "minimum" in schema and value < schema["minimum"]:
                out.append((path, f"{value} < minimum {schema['minimum']}"))
            if "maximum" in schema and value > schema["maximum"]:
                out.append((path, f"{value} > maximum {schema['maximum']}"))
            if "exclusiveMinimum" in schema and value <= schema["exclusiveMinimum"]:
                out.append((path, f"{value} <= exclusiveMinimum {schema['exclusiveMinimum']}"))
            if "exclusiveMaximum" in schema and value >= schema["exclusiveMaximum"]:
                out.append((path, f"{value} >= exclusiveMaximum {schema['exclusiveMaximum']}"))
        if isinstance(value, str) and "pattern" in schema and not re.search(schema["pattern"], value):
            out.append((path, f"{value!r} does not match {schema['pattern']}"))
        if isinstance(value, list):
            if "minItems" in schema and len(value) < schema["minItems"]:
                out.append((path, f"needs at least {schema['minItems']} items"))
            if "maxItems" in schema and len(value) > schema["maxItems"]:
                out.append((path, f"allows at most {schema['maxItems']} items"))
            if "items" in schema:
                for i, v in enumerate(value):
                    out += self.errors(v, schema["items"], path + [i])
        if isinstance(value, dict):
            props = schema.get("properties", {})
            for k in schema.get("required", []):
                if k not in value:
                    out.append((path, f"missing required property {k!r}"))
            for k, v in value.items():
                if k in props:
                    out += self.errors(v, props[k], path + [k])
                else:
                    extra = schema.get("additionalProperties", True)
                    if extra is False:
                        out.append((path + [k], "unknown property"))
                    elif isinstance(extra, dict):
                        out += self.errors(v, extra, path + [k])
        for sub in schema.get("allOf", []):
            out += self.errors(value, sub, path)
        if "anyOf" in schema:
            if not any(not self.errors(value, s, path) for s in schema["anyOf"]):
                out.append((path, "matches none of anyOf"))
        if "oneOf" in schema:
            n = sum(1 for s in schema["oneOf"] if not self.errors(value, s, path))
            if n != 1:
                # Report the closest branch's errors: the one with fewest.
                best = min((self.errors(value, s, path) for s in schema["oneOf"]), key=len)
                out += best if n == 0 and best else [(path, f"matches {n} of oneOf, needs exactly 1")]
        return out


def validate(value, schema):
    """Return a list of (json_pointer, message); empty when valid."""
    try:
        import jsonschema  # optional

        v = jsonschema.Draft202012Validator(schema)
        return [(_path(list(e.absolute_path)), e.message) for e in v.iter_errors(value)]
    except ImportError:
        pass
    return [(_path(p), m) for p, m in _Validator(schema).errors(value, schema, [])]


def load(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)
