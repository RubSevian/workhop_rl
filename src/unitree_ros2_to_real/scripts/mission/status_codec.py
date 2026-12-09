"""!
@brief Decode bounded status mappings while preserving the existing safe YAML scalar schema.

@details Canonical JSON and a restricted C++ flow-YAML subset use native JSON decoding. Other safe
    YAML, including nonfinite startup measurements, falls back to CSafeLoader or SafeLoader.
"""
import json
import re
from functools import lru_cache
import yaml

SAFE_STATUS_LOADER = getattr(yaml, 'CSafeLoader', yaml.SafeLoader)
_TOKENS = re.compile(r'"(?:[^"\\]|\\.)*"|[^{}\[\],:\s]+')
_INTEGER = re.compile(r'-?(?:0|[1-9][0-9]*)\Z')
_FLOAT = re.compile(r'-?(?:0|[1-9][0-9]*)\.[0-9]+(?:[eE][+-][0-9]+)?\Z')
_SCI_STRING = re.compile(r'[-+]?[0-9]+(?:\.[0-9]+)?[eE][+-]?[0-9]+\Z')
_PLAIN = re.compile(r'[A-Za-z_][A-Za-z0-9_./-]*\Z')
_BOOL = {value: literal for literal, values in (
    ('true', ('true','True','TRUE','yes','Yes','YES','on','On','ON')),
    ('false', ('false','False','FALSE','no','No','NO','off','Off','OFF')))
    for value in values}


@lru_cache(maxsize=512)
def _scalar_json(token):
    """!
    @brief Translate one permitted plain YAML scalar to its schema-compatible JSON spelling.

    @details This bounded-cache helper rejects unsupported tokens; it does not accept arbitrary YAML
        syntax.
    @param token Unquoted scalar token from the restricted flow-YAML path.
    @return A JSON token string preserving the supported YAML boolean, null, numeric or string type.
    @throws ValueError when the token is outside the restricted scalar grammar.
    """
    if token in _BOOL:return _BOOL[token]
    if token in ('~','null','Null','NULL'):return 'null'
    if _INTEGER.fullmatch(token) or _FLOAT.fullmatch(token):return token
    if _PLAIN.fullmatch(token) or _SCI_STRING.fullmatch(token):
        # Both whitelists contain only ASCII without quotes/control characters.
        return '"'+token+'"'
    raise ValueError('unsupported YAML scalar')


def _flow_mapping(text):
    """!
    @brief Decode only the deliberately restricted flow-YAML form emitted by native status
        producers.

    @details Scientific spellings treated as strings by the existing YAML schema retain that type.
        Unsupported quoting, nonfinite tokens or separators require the safe-loader fallback.
    @param text Complete text beginning with a mapping brace.
    @return The value decoded by the JSON parser; the public caller additionally requires a mapping.
    @throws ValueError for unsupported syntax or a JSON decoding failure.
    """
    if not text.startswith('{') or not text.rstrip().endswith('}'):
        raise ValueError('not a flow mapping')
    def scalar(match):
        """!
        @brief Replace one lexical token while retaining quoted JSON-compatible text.
        @param match Regular-expression match providing the original token and separator position.
        @return The replacement JSON token spelling.
        @throws ValueError for a noncanonical key separator or an unsupported scalar.
        """
        token=match.group()
        if token.startswith('"'):return token
        end=match.end()
        if end<len(text) and text[end]==':' and (end+1==len(text) or not text[end+1].isspace()):
            raise ValueError('noncanonical plain key separator')
        return (_scalar_json(token) if len(token)<=128
                else _scalar_json.__wrapped__(token))
    return json.loads(_TOKENS.sub(scalar,text))


def decode_status(text):
    """!
    @brief Decode a status payload and require a top-level mapping.

    @details Parsing does not validate producer identity, timestamp order or freshness; consumers
        apply those guards separately.
    @param text Status text, limited to 2,000,000 characters before parsing.
    @return A dictionary using the established safe YAML scalar types.
    @throws ValueError for oversized or non-mapping input; YAML parser errors propagate for
        malformed fallback syntax.
    """
    if len(text) > 2_000_000:
        raise ValueError('oversized input')
    # JSON status producers need no Python token-by-token YAML conversion.
    # Keep the existing YAML scalar types, including bare scientific strings.
    if text.lstrip().startswith(('{"', '{}')):
        try:
            value = json.loads(text, parse_float=_json_float, parse_constant=str)
        except (ValueError, OverflowError):
            pass
        else:
            if not isinstance(value, dict):
                raise ValueError('status must be a mapping')
            return value
    try:
        value = _flow_mapping(text)
    except (ValueError,OverflowError):
        value = yaml.load(text, Loader=SAFE_STATUS_LOADER)
    if not isinstance(value, dict):
        raise ValueError('status must be a mapping')
    return value


def _json_float(token):
    """!
    @brief Preserve YAML-compatible typing for a JSON floating-point token.
    @param token Numeric spelling supplied by json.loads parse_float.
    @return A float for the supported decimal grammar, otherwise the original scientific-notation
        string.
    """
    return float(token) if _FLOAT.fullmatch(token) else token
