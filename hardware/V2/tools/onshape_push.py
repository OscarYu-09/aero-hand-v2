"""Upload files into the AERO-HAND_V2_DS3215 Onshape document and create a named version.

usage: python onshape_push.py [--version NAME] path[=ElementName] ...
Keys come from ONSHAPE_ACCESS_KEY / ONSHAPE_SECRET_KEY; they are never written anywhere.
"""
import argparse, os, sys, time
import requests

BASE = "https://cad.onshape.com/api/v10"
DID = os.environ.get("V2_ONSHAPE_DID", "daab2a740d943c2373b2fb10")
S = requests.Session()
S.auth = (os.environ["ONSHAPE_ACCESS_KEY"], os.environ["ONSHAPE_SECRET_KEY"])
H = {"Accept": "application/json;charset=UTF-8; qs=0.09"}


def req(method, path, **kw):
    url = path if path.startswith("http") else BASE + path
    for _ in range(6):
        r = S.request(method, url, headers=H, timeout=600, allow_redirects=False, **kw)
        if r.status_code in (301, 302, 307, 308):
            url = r.headers["Location"]; continue
        if r.status_code == 429:
            time.sleep(int(r.headers.get("Retry-After", "10"))); continue
        break
    if r.status_code >= 300:
        raise SystemExit(f"{method} {path} -> HTTP {r.status_code} {r.text[:600]}")
    return r.json() if r.content else {}


def upload(wid, path, name, assembly=False):
    with open(path, "rb") as f:
        data = {"translate": "true", "flattenAssemblies": "false", "yAxisIsUp": "false",
                "allowFaultyParts": "true", "storeInDocument": "true", "encodedFilename": name,
                "importInBackground": "true"}
        res = req("POST", f"/blobelements/d/{DID}/w/{wid}", files={"file": (name, f, "application/octet-stream")}, data=data)
    tid = res.get("translationId")
    if not tid:
        raise SystemExit(f"{name}: uploaded as blob {res.get('id')} but no translation was started")
    for _ in range(600):
        t = req("GET", f"/translations/{tid}")
        if t["requestState"] != "ACTIVE":
            break
        time.sleep(8)
    print(name, "->", t["requestState"], t.get("failureReason") or "", t.get("resultElementIds"))
    return t


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--version"); ap.add_argument("--description", default="")
    ap.add_argument("files", nargs="*")
    a = ap.parse_args()
    wid = req("GET", f"/documents/{DID}")["defaultWorkspace"]["id"]
    for spec in a.files:
        p, _, n = spec.partition("=")
        upload(wid, p, n or os.path.basename(p))
    if a.version:
        v = req("POST", f"/documents/d/{DID}/versions",
                json={"documentId": DID, "workspaceId": wid, "name": a.version, "description": a.description})
        print("version", v.get("name"), v.get("id"))
    print("elements:")
    for e in req("GET", f"/documents/d/{DID}/w/{wid}/elements"):
        print("  ", e["elementType"], e["name"], e["id"])
