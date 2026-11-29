#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <ctime>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#ifndef _WIN32
#include <curl/curl.h>
#include <openssl/evp.h>
#include <openssl/hmac.h>
#include <openssl/rand.h>
#include <openssl/sha.h>
#include <zlib.h>
#endif

namespace aws {

inline std::string to_hex(const unsigned char* data, size_t len) {
    static const char* H = "0123456789abcdef";
    std::string out(len * 2, '0');
    for (size_t i = 0; i < len; ++i) {
        out[i * 2] = H[(data[i] >> 4) & 0xF];
        out[i * 2 + 1] = H[data[i] & 0xF];
    }
    return out;
}

inline bool from_hex(const std::string& hex, std::vector<unsigned char>& out) {
    if (hex.size() % 2 != 0) return false;
    out.resize(hex.size() / 2);
    auto nib = [](char c) -> int {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    };
    for (size_t i = 0; i < out.size(); ++i) {
        int a = nib(hex[i * 2]), b = nib(hex[i * 2 + 1]);
        if (a < 0 || b < 0) return false;
        out[i] = static_cast<unsigned char>((a << 4) | b);
    }
    return true;
}

inline std::string json_get_str(const std::string& j, const std::string& key) {
    std::string pat = "\"" + key + "\"";
    size_t p = j.find(pat);
    if (p == std::string::npos) return "";
    p = j.find(':', p + pat.size());
    if (p == std::string::npos) return "";
    p = j.find('"', p + 1);
    if (p == std::string::npos) return "";
    std::string val;
    for (size_t i = p + 1; i < j.size(); ++i) {
        if (j[i] == '\\' && i + 1 < j.size()) {
            val.push_back(j[++i]);
        } else if (j[i] == '"') {
            return val;
        } else {
            val.push_back(j[i]);
        }
    }
    return "";
}

inline std::string url_encode(const std::string& s, bool encode_slash) {
    static const char* H = "0123456789ABCDEF";
    std::string out;
    out.reserve(s.size());
    for (unsigned char c : s) {
        bool unreserved = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
                          (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '~' || c == '.';
        if (unreserved || (!encode_slash && c == '/')) {
            out.push_back(static_cast<char>(c));
        } else {
            out.push_back('%');
            out.push_back(H[(c >> 4) & 0xF]);
            out.push_back(H[c & 0xF]);
        }
    }
    return out;
}

inline bool const_time_eq(const std::string& a, const std::string& b) {
    if (a.size() != b.size()) return false;
    unsigned char diff = 0;
    for (size_t i = 0; i < a.size(); ++i) diff |= static_cast<unsigned char>(a[i] ^ b[i]);
    return diff == 0;
}

#ifndef _WIN32

inline std::vector<uint8_t> gzip_compress(const void* data, size_t len) {
    z_stream zs{};
    if (deflateInit2(&zs, 1, Z_DEFLATED, 15 + 16, 8, Z_DEFAULT_STRATEGY) != Z_OK) return {};
    zs.next_in = reinterpret_cast<Bytef*>(const_cast<void*>(data));
    zs.avail_in = static_cast<uInt>(len);
    std::vector<uint8_t> out(compressBound(static_cast<uLong>(len)) + 32);
    zs.next_out = out.data();
    zs.avail_out = static_cast<uInt>(out.size());
    int rc = deflate(&zs, Z_FINISH);
    size_t total = zs.total_out;
    deflateEnd(&zs);
    if (rc != Z_STREAM_END) return {};
    out.resize(total);
    return out;
}

inline std::string random_hex(size_t nbytes) {
    std::vector<unsigned char> buf(nbytes);
    RAND_bytes(buf.data(), static_cast<int>(nbytes));
    return to_hex(buf.data(), nbytes);
}

inline std::string sha256_hex(const void* data, size_t len) {
    unsigned char hash[SHA256_DIGEST_LENGTH];
    SHA256(reinterpret_cast<const unsigned char*>(data), len, hash);
    return to_hex(hash, SHA256_DIGEST_LENGTH);
}

inline std::vector<unsigned char> hmac_sha256_raw(const void* key, size_t klen, const std::string& msg) {
    unsigned char out[EVP_MAX_MD_SIZE];
    unsigned int olen = 0;
    HMAC(EVP_sha256(), key, static_cast<int>(klen),
         reinterpret_cast<const unsigned char*>(msg.data()), msg.size(), out, &olen);
    return std::vector<unsigned char>(out, out + olen);
}

inline std::string hmac_sha256_hex(const std::string& key, const std::string& msg) {
    auto raw = hmac_sha256_raw(key.data(), key.size(), msg);
    return to_hex(raw.data(), raw.size());
}

inline std::string pbkdf2_hex(const std::string& pw, const std::string& salt_hex) {
    std::vector<unsigned char> salt;
    if (!from_hex(salt_hex, salt)) return "";
    unsigned char out[32];
    PKCS5_PBKDF2_HMAC(pw.data(), static_cast<int>(pw.size()),
                      salt.data(), static_cast<int>(salt.size()),
                      120000, EVP_sha256(), 32, out);
    return to_hex(out, 32);
}

struct CurlBuf {
    std::string data;
};

inline size_t curl_write_cb(void* ptr, size_t sz, size_t nmemb, void* userdata) {
    auto* b = static_cast<CurlBuf*>(userdata);
    b->data.append(static_cast<const char*>(ptr), sz * nmemb);
    return sz * nmemb;
}

struct IamCreds {
    std::string ak;
    std::string sk;
    std::string token;
    int64_t fetched_at = 0;
};

class S3Client {
public:
    std::string bucket;
    std::string region;

    bool enabled() const { return !bucket.empty(); }

    bool get_object(const std::string& key, std::string& out_body, long& out_code) {
        return request("GET", "/" + url_encode(key, false), "", "", out_body, out_code);
    }

    bool put_object(const std::string& key, const void* body, size_t len, const std::string& ctype, long& out_code) {
        std::string resp;
        std::string b(static_cast<const char*>(body), len);
        return request("PUT", "/" + url_encode(key, false), "", b, resp, out_code, ctype);
    }

    bool list_keys(const std::string& prefix, int max_keys, std::vector<std::string>& out_names) {
        out_names.clear();
        std::string qs = "list-type=2&max-keys=" + std::to_string(max_keys) + "&prefix=" + url_encode(prefix, true);
        std::string resp;
        long code = 0;
        if (!request("GET", "/", qs, "", resp, code) || code != 200) return false;
        size_t pos = 0;
        while ((pos = resp.find("<Key>", pos)) != std::string::npos) {
            size_t end = resp.find("</Key>", pos + 5);
            if (end == std::string::npos) break;
            std::string k = resp.substr(pos + 5, end - (pos + 5));
            if (k.size() > prefix.size() && k.compare(0, prefix.size(), prefix) == 0) {
                out_names.push_back(k.substr(prefix.size()));
            }
            pos = end + 6;
        }
        std::sort(out_names.begin(), out_names.end());
        return true;
    }

private:
    std::mutex creds_mtx_;
    IamCreds creds_;

    bool refresh_creds(IamCreds& out) {
        std::lock_guard<std::mutex> lk(creds_mtx_);
        int64_t now = static_cast<int64_t>(std::time(nullptr));
        if (!creds_.ak.empty() && (now - creds_.fetched_at) < 300) {
            out = creds_;
            return true;
        }
        auto curl_simple = [](const char* method, const std::string& url, const std::string& hdr, std::string& body) -> long {
            CURL* c = curl_easy_init();
            if (!c) return 0;
            CurlBuf buf;
            struct curl_slist* sl = nullptr;
            if (!hdr.empty()) sl = curl_slist_append(sl, hdr.c_str());
            curl_easy_setopt(c, CURLOPT_URL, url.c_str());
            curl_easy_setopt(c, CURLOPT_CUSTOMREQUEST, method);
            if (sl) curl_easy_setopt(c, CURLOPT_HTTPHEADER, sl);
            curl_easy_setopt(c, CURLOPT_WRITEFUNCTION, curl_write_cb);
            curl_easy_setopt(c, CURLOPT_WRITEDATA, &buf);
            curl_easy_setopt(c, CURLOPT_TIMEOUT, 5L);
            CURLcode rc = curl_easy_perform(c);
            long code = 0;
            curl_easy_getinfo(c, CURLINFO_RESPONSE_CODE, &code);
            if (sl) curl_slist_free_all(sl);
            curl_easy_cleanup(c);
            if (rc == CURLE_OK) body = std::move(buf.data);
            return (rc == CURLE_OK) ? code : 0;
        };

        std::string imds_tok;
        if (curl_simple("PUT", "http://169.254.169.254/latest/api/token", "X-aws-ec2-metadata-token-ttl-seconds: 21600", imds_tok) != 200)
            return false;
        std::string role;
        if (curl_simple("GET", "http://169.254.169.254/latest/meta-data/iam/security-credentials/", "X-aws-ec2-metadata-token: " + imds_tok, role) != 200)
            return false;
        while (!role.empty() && (role.back() == '\n' || role.back() == '\r')) role.pop_back();
        std::string j;
        if (curl_simple("GET", "http://169.254.169.254/latest/meta-data/iam/security-credentials/" + role, "X-aws-ec2-metadata-token: " + imds_tok, j) != 200)
            return false;

        creds_.ak = json_get_str(j, "AccessKeyId");
        creds_.sk = json_get_str(j, "SecretAccessKey");
        creds_.token = json_get_str(j, "Token");
        creds_.fetched_at = now;
        out = creds_;
        return !out.ak.empty() && !out.sk.empty();
    }

    bool request(const std::string& method, const std::string& canon_uri, const std::string& canon_qs,
                 const std::string& body, std::string& out_body, long& out_code, const std::string& ctype = "") {
        IamCreds cr;
        if (!refresh_creds(cr)) return false;

        std::time_t t = std::time(nullptr);
        std::tm gmt{};
        gmtime_r(&t, &gmt);
        char amz_date[32], date_stamp[16];
        std::strftime(amz_date, sizeof(amz_date), "%Y%m%dT%H%M%SZ", &gmt);
        std::strftime(date_stamp, sizeof(date_stamp), "%Y%m%d", &gmt);

        std::string host = bucket + ".s3." + region + ".amazonaws.com";
        std::string payload_hash = sha256_hex(body.data(), body.size());

        std::string canon_hdrs = "host:" + host + "\nx-amz-content-sha256:" + payload_hash + "\nx-amz-date:" + amz_date + "\n";
        std::string signed_hdrs = "host;x-amz-content-sha256;x-amz-date";
        if (!cr.token.empty()) {
            canon_hdrs += "x-amz-security-token:" + cr.token + "\n";
            signed_hdrs += ";x-amz-security-token";
        }

        std::string canon_req = method + "\n" + canon_uri + "\n" + canon_qs + "\n" + canon_hdrs + "\n" + signed_hdrs + "\n" + payload_hash;
        std::string scope = std::string(date_stamp) + "/" + region + "/s3/aws4_request";
        std::string sts = std::string("AWS4-HMAC-SHA256\n") + amz_date + "\n" + scope + "\n" + sha256_hex(canon_req.data(), canon_req.size());

        std::string k0 = "AWS4" + cr.sk;
        auto k_date = hmac_sha256_raw(k0.data(), k0.size(), date_stamp);
        auto k_reg = hmac_sha256_raw(k_date.data(), k_date.size(), region);
        auto k_svc = hmac_sha256_raw(k_reg.data(), k_reg.size(), "s3");
        auto k_sig = hmac_sha256_raw(k_svc.data(), k_svc.size(), "aws4_request");
        auto sig_raw = hmac_sha256_raw(k_sig.data(), k_sig.size(), sts);
        std::string sig = to_hex(sig_raw.data(), sig_raw.size());

        std::string auth = "AWS4-HMAC-SHA256 Credential=" + cr.ak + "/" + scope + ", SignedHeaders=" + signed_hdrs + ", Signature=" + sig;
        std::string url = "https://" + host + canon_uri + (canon_qs.empty() ? "" : "?" + canon_qs);

        CURL* c = curl_easy_init();
        if (!c) return false;
        CurlBuf rbuf;
        struct curl_slist* sl = nullptr;
        sl = curl_slist_append(sl, ("Host: " + host).c_str());
        sl = curl_slist_append(sl, ("x-amz-content-sha256: " + payload_hash).c_str());
        sl = curl_slist_append(sl, ("x-amz-date: " + std::string(amz_date)).c_str());
        if (!cr.token.empty()) sl = curl_slist_append(sl, ("x-amz-security-token: " + cr.token).c_str());
        sl = curl_slist_append(sl, ("Authorization: " + auth).c_str());
        if (!ctype.empty()) sl = curl_slist_append(sl, ("Content-Type: " + ctype).c_str());

        curl_easy_setopt(c, CURLOPT_URL, url.c_str());
        curl_easy_setopt(c, CURLOPT_CUSTOMREQUEST, method.c_str());
        curl_easy_setopt(c, CURLOPT_HTTPHEADER, sl);
        if (method == "PUT") {
            curl_easy_setopt(c, CURLOPT_POSTFIELDS, body.data());
            curl_easy_setopt(c, CURLOPT_POSTFIELDSIZE, static_cast<long>(body.size()));
        }
        curl_easy_setopt(c, CURLOPT_WRITEFUNCTION, curl_write_cb);
        curl_easy_setopt(c, CURLOPT_WRITEDATA, &rbuf);
        curl_easy_setopt(c, CURLOPT_TIMEOUT, 15L);

        CURLcode rc = curl_easy_perform(c);
        out_code = 0;
        curl_easy_getinfo(c, CURLINFO_RESPONSE_CODE, &out_code);
        curl_slist_free_all(sl);
        curl_easy_cleanup(c);
        if (rc == CURLE_OK) out_body = std::move(rbuf.data);
        return rc == CURLE_OK;
    }
};

#endif

} // namespace aws
