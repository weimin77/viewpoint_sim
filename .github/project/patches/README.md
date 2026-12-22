# Viewpoint template changes

**Revision.** viewpoint.patch md5=c514def2

Apply to the pinned upstream files. Removal conditions are recorded in scaffold.json.

- .github/CODEOWNERS — Route reviews to the repository owner.
- .github/misc/build_backend.py — Publish service entry points, preserve license paths and restrict source archives to project inputs.
- .github/misc/meta.py — Validate Tk and HTTP entry points and expose service metadata.
- .github/misc/tests/test_gui_capability.py — Exclude captures and site-specific robot settings from temporary GUI fixtures.
- .github/workflows/ci-build-test.yml — Test supported Python versions with Linux rendering dependencies.
- .github/workflows/ci-tests.yml — Test supported Python versions with Linux rendering dependencies.
