"""Tests for filtering visually repeated camera frames."""

import numpy as np

from practica2.nodo_ingesta import _firma_visual, _imagen_repetida


def test_ignora_diferencias_minimas_del_sensor():
    """Treat small sensor noise as the same image."""
    imagen = np.full((480, 640, 3), 120, dtype=np.uint8)
    ruido = np.random.default_rng(42).integers(
        -2,
        3,
        size=imagen.shape,
        dtype=np.int16,
    )
    imagen_con_ruido = np.clip(
        imagen.astype(np.int16) + ruido,
        0,
        255,
    ).astype(np.uint8)

    firmas_almacenadas = [_firma_visual(imagen)]

    assert _imagen_repetida(_firma_visual(imagen_con_ruido), firmas_almacenadas)


def test_acepta_un_cambio_apreciable_de_escena():
    """Accept an image with a meaningful change in the scene."""
    imagen = np.full((480, 640, 3), 120, dtype=np.uint8)
    imagen_distinta = imagen.copy()
    imagen_distinta[:, :320] = 220

    firmas_almacenadas = [_firma_visual(imagen)]

    assert not _imagen_repetida(_firma_visual(imagen_distinta), firmas_almacenadas)
