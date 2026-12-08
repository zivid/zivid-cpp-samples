use std::ops::Index;

/// Row-major 2D array, the shape of an organized point cloud, a depth map or an image.
///
/// Index with `[(row, column)]`, which panics when out of bounds, or use [`Array2D::get`].
#[derive(Debug, Clone, PartialEq)]
pub struct Array2D<T> {
    data: Vec<T>,
    width: usize,
    height: usize,
}

impl<T> Array2D<T> {
    /// Wraps `data`, which must hold `width * height` elements stored row by row.
    ///
    /// # Panics
    ///
    /// Panics if `data.len()` is not `width * height`.
    pub fn from_vec(data: Vec<T>, width: usize, height: usize) -> Self {
        assert_eq!(
            data.len(),
            width * height,
            "Array2D of {width} x {height} needs {} elements, got {}",
            width * height,
            data.len()
        );
        Self {
            data,
            width,
            height,
        }
    }

    pub fn width(&self) -> usize {
        self.width
    }

    pub fn height(&self) -> usize {
        self.height
    }

    pub fn len(&self) -> usize {
        self.data.len()
    }

    pub fn is_empty(&self) -> bool {
        self.data.is_empty()
    }

    pub fn get(&self, row: usize, column: usize) -> Option<&T> {
        if row < self.height && column < self.width {
            self.data.get(row * self.width + column)
        } else {
            None
        }
    }

    pub fn row(&self, row: usize) -> Option<&[T]> {
        if row < self.height {
            Some(&self.data[row * self.width..(row + 1) * self.width])
        } else {
            None
        }
    }

    pub fn rows(&self) -> impl Iterator<Item = &[T]> {
        (0..self.height).map(move |row| &self.data[row * self.width..(row + 1) * self.width])
    }

    pub fn iter(&self) -> std::slice::Iter<'_, T> {
        self.data.iter()
    }

    pub fn as_slice(&self) -> &[T] {
        &self.data
    }

    pub fn into_vec(self) -> Vec<T> {
        self.data
    }
}

impl<T> Index<(usize, usize)> for Array2D<T> {
    type Output = T;

    fn index(&self, (row, column): (usize, usize)) -> &T {
        self.get(row, column).unwrap_or_else(|| {
            panic!(
                "index ({row}, {column}) is out of bounds for Array2D of {} x {} (width x height)",
                self.width, self.height
            )
        })
    }
}

impl<'a, T> IntoIterator for &'a Array2D<T> {
    type Item = &'a T;
    type IntoIter = std::slice::Iter<'a, T>;

    fn into_iter(self) -> Self::IntoIter {
        self.data.iter()
    }
}

#[cfg(test)]
mod tests {
    use super::Array2D;

    fn two_by_three() -> Array2D<u32> {
        Array2D::from_vec(vec![0, 1, 2, 10, 11, 12], 3, 2)
    }

    #[test]
    fn indexes_row_major() {
        let array = two_by_three();
        assert_eq!(array.width(), 3);
        assert_eq!(array.height(), 2);
        assert_eq!(array.len(), 6);
        assert_eq!(array[(0, 2)], 2);
        assert_eq!(array[(1, 0)], 10);
        assert_eq!(array.get(1, 2), Some(&12));
    }

    #[test]
    fn get_rejects_column_past_width_even_inside_buffer() {
        let array = two_by_three();
        assert_eq!(array.get(0, 3), None);
        assert_eq!(array.get(2, 0), None);
    }

    #[test]
    #[should_panic(expected = "index (0, 3) is out of bounds for Array2D of 3 x 2")]
    fn index_panics_out_of_bounds() {
        let _ = two_by_three()[(0, 3)];
    }

    #[test]
    fn iterates_rows() {
        let array = two_by_three();
        let rows: Vec<&[u32]> = array.rows().collect();
        assert_eq!(rows, vec![&[0, 1, 2][..], &[10, 11, 12][..]]);
        assert_eq!(array.row(1), Some(&[10, 11, 12][..]));
        assert_eq!(array.row(2), None);
    }

    #[test]
    fn empty_array_has_no_rows() {
        let array: Array2D<u32> = Array2D::from_vec(Vec::new(), 0, 0);
        assert!(array.is_empty());
        assert_eq!(array.rows().count(), 0);
    }

    #[test]
    #[should_panic(expected = "Array2D of 2 x 2 needs 4 elements, got 3")]
    fn from_vec_panics_on_size_mismatch() {
        let _ = Array2D::from_vec(vec![1, 2, 3], 2, 2);
    }
}
